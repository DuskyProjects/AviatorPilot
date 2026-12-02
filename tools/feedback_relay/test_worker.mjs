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

// 3. End-to-end Worker request handling, Issues-only token scope, and per-IP rate limiting
resetRateLimitsForTests()
const env = {
  GITHUB_APP_ID: "123456",
  GITHUB_INSTALLATION_ID: "987654",
  GITHUB_APP_PRIVATE_KEY: pkcs1Pem,
  GITHUB_REPO: "DuskyProjects/AviatorPilot",
}

const health = await handleRequest(new Request("https://relay.example/health"), env)
assert.equal(health.status, 200)
assert.equal((await health.json()).configured, true)

const calls = []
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
    return new Response(JSON.stringify({ number: 42, html_url: "https://github.com/DuskyProjects/AviatorPilot/issues/42" }), { status: 201 })
  }
  throw new Error(`Unexpected fetch: ${url}`)
}

const makeReq = (ip = "203.0.113.10") => new Request("https://relay.example/v1/feedback", {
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
  }),
})

for (let i = 0; i < 3; i++) {
  const res = await handleRequest(makeReq(), env, { fetcher: mockFetch, nowMs: 1_764_600_000_000 + i * 1000 })
  assert.equal(res.status, 201)
  const json = await res.json()
  assert.equal(json.issueNumber, 42)
  assert.equal(json.issueUrl, "https://github.com/DuskyProjects/AviatorPilot/issues/42")
}

// 4th submission within 1 hour from same IP is rate-limited (429)
const blocked = await handleRequest(makeReq(), env, { fetcher: mockFetch, nowMs: 1_764_600_005_000 })
assert.equal(blocked.status, 429)

// Invalid category rejected (400)
const badCat = await handleRequest(new Request("https://relay.example/v1/feedback", {
  method: "POST",
  headers: { "Content-Type": "application/json", "cf-connecting-ip": "203.0.113.99" },
  body: JSON.stringify({ version: 1, category: "hack", severity: "minor", title: "Valid title", body: "Valid description text here." }),
}), env, { fetcher: mockFetch })
assert.equal(badCat.status, 400)

console.log("ALL FEEDBACK RELAY WORKER TESTS PASSED")
