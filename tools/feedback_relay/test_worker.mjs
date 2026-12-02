import assert from "node:assert/strict"
import { generateKeyPairSync, createVerify } from "node:crypto"
import {
  createGitHubAppJwt,
  handleRequest,
  neutralizeMentions,
  pemToPkcs8Der,
  resetRateLimitsForTests,
  scrubPii,
} from "./worker.js"

// 1. PII & secret scrubber + @mention neutralization
const dirty = [
  "VIN 5LM5J7XC0LGL00001 and email driver@example.com",
  "IP 10.0.0.154 localhost 127.0.0.1",
  "token ghp_1234567890abcdefghijklmnop Bearer=supersecretvalue",
  "dongle_id: abcdef1234567890",
  "Hello @torvalds and (@commaai)",
].join("\n")
const clean = neutralizeMentions(scrubPii(dirty))
assert.doesNotMatch(clean, /5LM5J7XC0LGL00001/)
assert.doesNotMatch(clean, /driver@example\.com/)
assert.doesNotMatch(clean, /10\.0\.0\.154/)
assert.match(clean, /127\.0\.0\.1/)
assert.doesNotMatch(clean, /ghp_1234567890/)
assert.doesNotMatch(clean, /supersecretvalue/)
assert.doesNotMatch(clean, /abcdef1234567890/)
assert.match(clean, /`@torvalds`/)
assert.match(clean, /\(`@commaai`\)/)

// 2. Real RSA-2048 JWT signing works for BOTH PKCS#1 (GitHub default) and PKCS#8 PEMs
const { publicKey, privateKey } = generateKeyPairSync("rsa", { modulusLength: 2048 })
const pkcs1Pem = privateKey.export({ type: "pkcs1", format: "pem" })
const pkcs8Pem = privateKey.export({ type: "pkcs8", format: "pem" })
assert.ok(pkcs1Pem.includes("BEGIN RSA PRIVATE KEY"))
assert.ok(pkcs8Pem.includes("BEGIN PRIVATE KEY"))
assert.ok(pemToPkcs8Der(pkcs1Pem).length > 100)

for (const pem of [pkcs1Pem, pkcs8Pem]) {
  const jwt = await createGitHubAppJwt("123456", pem, 1_764_600_000)
  const [h, p, s] = jwt.split(".")
  const verifier = createVerify("RSA-SHA256")
  verifier.update(`${h}.${p}`)
  assert.equal(verifier.verify(publicKey, Buffer.from(s, "base64url")), true)
}

// 3. End-to-end Worker request handling, Issues-only token scope, extraComments, dedup, phone relay, and rate limiting
resetRateLimitsForTests()
const env = {
  GITHUB_APP_ID: "123456",
  GITHUB_INSTALLATION_ID: "987654",
  GITHUB_APP_PRIVATE_KEY: pkcs1Pem,
  GITHUB_REPO: "DuskyProjects/AviatorPilot",
}

const health = await handleRequest(new Request("https://relay.example/health"), env)
assert.equal(health.status, 200)
const healthJson = await health.json()
assert.equal(healthJson.configured, true)
assert.equal(healthJson.supportsExtraComments, true)
assert.equal(healthJson.supportsPhoneRelay, true)
assert.equal(healthJson.supportsDedup, true)

// Phone cellular relay HTML page serves cleanly with strict CSP
const submitPage = await handleRequest(new Request("https://relay.example/submit"), env)
assert.equal(submitPage.status, 200)
assert.match(submitPage.headers.get("content-type"), /text\/html/)
assert.match(submitPage.headers.get("content-security-policy"), /connect-src 'self'/)
const submitHtml = await submitPage.text()
assert.match(submitHtml, /Send AviatorPilot Feedback/)

const calls = []
let nextIssue = 42
const mockFetch = async (url, opts) => {
  calls.push({ url, opts })
  if (url.includes("/access_tokens")) {
    const reqBody = JSON.parse(opts.body)
    assert.deepEqual(reqBody.permissions, { issues: "write" })
    assert.deepEqual(reqBody.repositories, ["AviatorPilot"])
    return new Response(JSON.stringify({ token: "ghs_mock_installation_token" }), { status: 201 })
  }
  if (url.endsWith("/repos/DuskyProjects/AviatorPilot/issues")) {
    const reqBody = JSON.parse(opts.body)
    assert.doesNotMatch(reqBody.body, /5LM5J7XC0LGL00001/)
    assert.ok(reqBody.labels.includes("feedback"))
    assert.ok(reqBody.labels.includes("category:steering"))
    assert.ok(reqBody.labels.includes("brand:ford"))
    const num = nextIssue++
    return new Response(JSON.stringify({ number: num, html_url: `https://github.com/DuskyProjects/AviatorPilot/issues/${num}` }), { status: 201 })
  }
  if (/\/repos\/DuskyProjects\/AviatorPilot\/issues\/\d+\/comments$/.test(url)) {
    const reqBody = JSON.parse(opts.body)
    assert.doesNotMatch(reqBody.body, /5LM5J7XC0LGL00001/)
    assert.match(reqBody.body, /`@pingme`/)
    return new Response(JSON.stringify({ id: 9001 }), { status: 201 })
  }
  throw new Error(`Unexpected fetch: ${url}`)
}

const makeReq = (ip = "203.0.113.10", overrides = {}) => new Request("https://relay.example/v1/feedback", {
  method: "POST",
  headers: { "Content-Type": "application/json", "cf-connecting-ip": ip },
  body: JSON.stringify({
    version: 1,
    category: "steering",
    severity: "minor",
    vehicle: "FORD_F_150_MK14",
    brand: "ford",
    title: "[FORD_F_150_MK14] Mild understeer on 45 mph ramp",
    body: "Tested on ramp, accidentally pasted VIN 5LM5J7XC0LGL00001 and @someone.",
    ...overrides,
  }),
})

// Submission with extraComments + clientRequestId creates issue + comment
const firstRes = await handleRequest(
  makeReq("203.0.113.10", {
    clientRequestId: "apfb_0123456789abcdef01234567",
    extraComments: ["Extended logs with VIN 5LM5J7XC0LGL00001 and @pingme"],
  }),
  env,
  { fetcher: mockFetch, nowMs: 1_764_600_000_000 },
)
assert.equal(firstRes.status, 201)
const firstJson = await firstRes.json()
assert.equal(firstJson.issueNumber, 42)
assert.equal(firstJson.commentsPosted, 1)

// Re-sending the SAME clientRequestId (e.g., comma outbox flushing after phone already sent) deduplicates cleanly!
const callsBeforeDedup = calls.length
const dedupRes = await handleRequest(
  makeReq("203.0.113.99", {
    clientRequestId: "apfb_0123456789abcdef01234567",
  }),
  env,
  { fetcher: mockFetch, nowMs: 1_764_600_000_500 },
)
assert.equal(dedupRes.status, 200)
const dedupJson = await dedupRes.json()
assert.equal(dedupJson.duplicate, true)
assert.equal(dedupJson.issueNumber, 42)
assert.equal(calls.length, callsBeforeDedup)

// 2 more distinct submits hit 3/hr per-IP cap
for (let i = 1; i < 3; i++) {
  const res = await handleRequest(makeReq("203.0.113.10"), env, { fetcher: mockFetch, nowMs: 1_764_600_000_000 + i * 1000 })
  assert.equal(res.status, 201)
}

// 4th submission within 1 hour from same IP is rate-limited (429)
const blocked = await handleRequest(makeReq("203.0.113.10"), env, { fetcher: mockFetch, nowMs: 1_764_600_005_000 })
assert.equal(blocked.status, 429)

// Invalid clientRequestId rejected (400)
const badCid = await handleRequest(makeReq("203.0.113.77", { clientRequestId: "../hack" }), env, { fetcher: mockFetch })
assert.equal(badCid.status, 400)

// Invalid category rejected (400)
const badCat = await handleRequest(new Request("https://relay.example/v1/feedback", {
  method: "POST",
  headers: { "Content-Type": "application/json", "cf-connecting-ip": "203.0.113.99" },
  body: JSON.stringify({ version: 1, category: "hack", severity: "minor", title: "Valid title", body: "Valid description text here." }),
}), env, { fetcher: mockFetch })
assert.equal(badCat.status, 400)

console.log("ALL FEEDBACK RELAY WORKER TESTS PASSED")
