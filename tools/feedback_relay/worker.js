/**
 * AviatorPilot Secure Feedback Relay (Cloudflare Worker, zero npm dependencies).
 *
 * Security model:
 * - Authenticates as a scoped GitHub App installed ONLY on DuskyProjects/AviatorPilot
 *   with ONLY `Issues: Read & write` (zero git/branch/code/PR/Actions permissions).
 * - Private key & IDs live exclusively in encrypted Cloudflare Worker Secrets
 *   (GITHUB_APP_ID, GITHUB_INSTALLATION_ID, GITHUB_APP_PRIVATE_KEY).
 * - Enforces payload size cap, strict allowlisted schema, per-IP & global rate limits,
 *   clientRequestId deduplication (for safe offline-outbox + phone-cellular delivery),
 *   server-side PII/secret scrubbing, and @mention neutralization on issue body and comments.
 */

const DEFAULT_REPO = "DuskyProjects/AviatorPilot"
const MAX_BODY_BYTES = 150 * 1024
const MAX_TITLE_LEN = 160
const MAX_ISSUE_BODY_LEN = 48_000
const MAX_EXTRA_COMMENTS = 2
const MAX_COMMENT_LEN = 48_000
const IP_WINDOW_MS = 60 * 60 * 1000
const IP_MAX_PER_HOUR = 3
const GLOBAL_WINDOW_MS = 24 * 60 * 60 * 1000
const GLOBAL_MAX_PER_DAY = 50
const DEDUP_TTL_SEC = 7 * 24 * 60 * 60
const CLIENT_REQ_ID_RE = /^apfb_[a-f0-9]{16,40}$/

const ALLOWED_CATEGORIES = new Map([
  ["steering", "category:steering"],
  ["braking", "category:braking"],
  ["lane-centering", "category:lane-centering"],
  ["model", "category:model"],
  ["ui-stratosphere", "category:ui"],
  ["bug", "category:bug"],
  ["car-support", "category:car-support"],
])

const ALLOWED_SEVERITIES = new Map([
  ["minor", "severity:minor"],
  ["annoying", "severity:annoying"],
  ["major", "severity:major"],
  ["safety", "severity:safety"],
])

// In-isolate fallback state when KV binding RATE_LIMIT_KV is not configured (e.g., unit tests).
const memIpHits = new Map()
const memGlobalHits = []
const memDedup = new Map()

export function scrubPii(text) {
  if (typeof text !== "string" || !text) return ""
  let out = text
  out = out.replace(/("?(?:dongle_?id|serial|carVin|vin)"?\s*[:=]\s*"?)([A-Za-z0-9_-]{6,})("?)/gi, "$1[REDACTED]$3")
  out = out.replace(/\b(?:gh[pousr]_[A-Za-z0-9_]{20,}|github_pat_[A-Za-z0-9_]{20,}|eyJ[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}|AIza[0-9A-Za-z_-]{30,})\b/g, "[REDACTED_TOKEN]")
  out = out.replace(/\b(Bearer|Authorization|Token|Password|Passphrase|Secret)\s*[:=]\s*[^\s,;"']+/gi, "$1=[REDACTED]")
  out = out.replace(/\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b/g, "[REDACTED_EMAIL]")
  out = out.replace(/\b(?!127\.0\.0\.1\b)(?:(?:25[0-5]|2[0-4]\d|1?\d?\d)\.){3}(?:25[0-5]|2[0-4]\d|1?\d?\d)\b/g, "[REDACTED_IP]")
  out = out.replace(/\b(?=[A-HJ-NPR-Z0-9]{17}\b)(?=[A-HJ-NPR-Z0-9]*[A-HJ-NPR-Z])(?=[A-HJ-NPR-Z0-9]*[0-9])[A-HJ-NPR-Z0-9]{17}\b/g, "[REDACTED_VIN]")
  return out
}

export function neutralizeMentions(text) {
  return String(text || "").replace(/(^|[\s(])@([A-Za-z0-9](?:[A-Za-z0-9-]{0,38}))/g, "$1`@$2`")
}

function base64UrlEncode(bytes) {
  let binary = ""
  const arr = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes)
  for (let i = 0; i < arr.length; i++) binary += String.fromCharCode(arr[i])
  return btoa(binary).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "")
}

function base64Decode(b64) {
  const clean = b64.replace(/\s+/g, "")
  const binary = atob(clean)
  const out = new Uint8Array(binary.length)
  for (let i = 0; i < binary.length; i++) out[i] = binary.charCodeAt(i)
  return out
}

function derLen(len) {
  if (len < 0x80) return new Uint8Array([len])
  if (len < 0x100) return new Uint8Array([0x81, len])
  return new Uint8Array([0x82, (len >> 8) & 0xff, len & 0xff])
}

function concatBytes(...arrays) {
  const total = arrays.reduce((sum, a) => sum + a.length, 0)
  const out = new Uint8Array(total)
  let offset = 0
  for (const a of arrays) {
    out.set(a, offset)
    offset += a.length
  }
  return out
}

/**
 * Wrap a PKCS#1 RSAPrivateKey DER buffer (GitHub App default download format)
 * into PKCS#8 PrivateKeyInfo DER so WebCrypto `importKey("pkcs8", ...)` accepts it natively.
 */
export function pemToPkcs8Der(pem) {
  const normalized = String(pem || "").replace(/\\n/g, "\n").trim()
  const isPkcs1 = normalized.includes("BEGIN RSA PRIVATE KEY")
  const b64 = normalized
    .replace(/-----BEGIN [A-Z0-9 ]+-----/g, "")
    .replace(/-----END [A-Z0-9 ]+-----/g, "")
  const der = base64Decode(b64)
  if (!isPkcs1) return der
  // PKCS#8 PrivateKeyInfo = SEQUENCE { version(0), algId(rsaEncryption, NULL), OCTET STRING(pkcs1Der) }
  const version = new Uint8Array([0x02, 0x01, 0x00])
  const algId = new Uint8Array([
    0x30, 0x0d,
    0x06, 0x09, 0x2a, 0x86, 0x48, 0x86, 0xf7, 0x0d, 0x01, 0x01, 0x01,
    0x05, 0x00,
  ])
  const octStr = concatBytes(new Uint8Array([0x04]), derLen(der.length), der)
  const seqBody = concatBytes(version, algId, octStr)
  return concatBytes(new Uint8Array([0x30]), derLen(seqBody.length), seqBody)
}

export async function createGitHubAppJwt(appId, privateKeyPem, nowSec = Math.floor(Date.now() / 1000)) {
  const header = base64UrlEncode(new TextEncoder().encode(JSON.stringify({ alg: "RS256", typ: "JWT" })))
  const payload = base64UrlEncode(new TextEncoder().encode(JSON.stringify({
    iat: nowSec - 60,
    exp: nowSec + 540,
    iss: String(appId).trim(),
  })))
  const signingInput = `${header}.${payload}`
  const pkcs8 = pemToPkcs8Der(privateKeyPem)
  const key = await crypto.subtle.importKey(
    "pkcs8",
    pkcs8,
    { name: "RSASSA-PKCS1-v1_5", hash: "SHA-256" },
    false,
    ["sign"],
  )
  const sig = await crypto.subtle.sign(
    "RSASSA-PKCS1-v1_5",
    key,
    new TextEncoder().encode(signingInput),
  )
  return `${signingInput}.${base64UrlEncode(new Uint8Array(sig))}`
}

async function mintInstallationToken(env, fetcher) {
  const jwt = await createGitHubAppJwt(env.GITHUB_APP_ID, env.GITHUB_APP_PRIVATE_KEY)
  const repoFull = env.GITHUB_REPO || DEFAULT_REPO
  const repoName = repoFull.split("/")[1]
  const res = await fetcher(
    `https://api.github.com/app/installations/${encodeURIComponent(String(env.GITHUB_INSTALLATION_ID).trim())}/access_tokens`,
    {
      method: "POST",
      headers: {
        Authorization: `Bearer ${jwt}`,
        Accept: "application/vnd.github+json",
        "X-GitHub-Api-Version": "2022-11-28",
        "User-Agent": "AviatorPilot-Feedback-Relay/1.0",
        "Content-Type": "application/json",
      },
      // Narrowest possible token scope: ONLY Issues write on this single repository.
      body: JSON.stringify({
        repositories: [repoName],
        permissions: { issues: "write" },
      }),
    },
  )
  if (!res.ok) {
    throw new Error(`GitHub App token request failed (${res.status})`)
  }
  const data = await res.json()
  if (!data?.token) throw new Error("GitHub App token response missing token")
  return data.token
}

export function validateFeedbackPayload(raw) {
  if (!raw || typeof raw !== "object" || Array.isArray(raw)) {
    return { error: "Request body must be a JSON object." }
  }
  if (raw.version !== 1) return { error: "Unsupported feedback payload version." }
  const catLabel = ALLOWED_CATEGORIES.get(raw.category)
  if (!catLabel) return { error: "Invalid feedback category." }
  const sevLabel = ALLOWED_SEVERITIES.get(raw.severity)
  if (!sevLabel) return { error: "Invalid feedback severity." }

  const title = scrubPii(String(raw.title || "").trim()).replace(/[\r\n]+/g, " ")
  if (title.length < 5 || title.length > MAX_TITLE_LEN) {
    return { error: `Title must be 5 to ${MAX_TITLE_LEN} characters.` }
  }
  const bodyRaw = String(raw.body || "").trim()
  if (bodyRaw.length < 10 || bodyRaw.length > MAX_ISSUE_BODY_LEN) {
    return { error: `Body must be 10 to ${MAX_ISSUE_BODY_LEN} characters.` }
  }
  const body = neutralizeMentions(scrubPii(bodyRaw))

  const extraComments = []
  if (raw.extraComments !== undefined) {
    if (!Array.isArray(raw.extraComments) || raw.extraComments.length > MAX_EXTRA_COMMENTS) {
      return { error: `extraComments must be an array of at most ${MAX_EXTRA_COMMENTS} items.` }
    }
    for (const item of raw.extraComments) {
      if (typeof item !== "string") return { error: "Each extra comment must be a string." }
      const trimmed = item.trim()
      if (!trimmed) continue
      if (trimmed.length > MAX_COMMENT_LEN) {
        return { error: `Each extra comment must be at most ${MAX_COMMENT_LEN} characters.` }
      }
      extraComments.push(neutralizeMentions(scrubPii(trimmed)))
    }
  }

  let clientRequestId = ""
  if (raw.clientRequestId !== undefined && raw.clientRequestId !== null && raw.clientRequestId !== "") {
    const cid = String(raw.clientRequestId).trim()
    if (!CLIENT_REQ_ID_RE.test(cid)) {
      return { error: "Invalid clientRequestId format." }
    }
    clientRequestId = cid
  }

  const labels = ["feedback", catLabel, sevLabel]
  const brand = String(raw.brand || "").toLowerCase().trim()
  if (/^[a-z0-9_-]{2,24}$/.test(brand) && brand !== "unknown") {
    labels.push(`brand:${brand}`)
  }

  return { title, body, labels, extraComments, clientRequestId }
}

async function getDedupRecord(env, clientRequestId) {
  if (!clientRequestId) return null
  const key = `dedup:${clientRequestId}`
  if (env.RATE_LIMIT_KV) {
    const raw = await env.RATE_LIMIT_KV.get(key)
    if (!raw) return null
    try {
      return JSON.parse(raw)
    } catch {
      return null
    }
  }
  return memDedup.get(key) || null
}

async function saveDedupRecord(env, clientRequestId, record) {
  if (!clientRequestId) return
  const key = `dedup:${clientRequestId}`
  if (env.RATE_LIMIT_KV) {
    await env.RATE_LIMIT_KV.put(key, JSON.stringify(record), { expirationTtl: DEDUP_TTL_SEC })
    return
  }
  memDedup.set(key, record)
}

async function checkRateLimit(env, ip, nowMs = Date.now()) {
  if (env.RATE_LIMIT_KV) {
    const ipKey = `ip:${ip}:${Math.floor(nowMs / IP_WINDOW_MS)}`
    const dayKey = `global:${Math.floor(nowMs / GLOBAL_WINDOW_MS)}`
    const [ipCountRaw, dayCountRaw] = await Promise.all([
      env.RATE_LIMIT_KV.get(ipKey),
      env.RATE_LIMIT_KV.get(dayKey),
    ])
    const ipCount = Number(ipCountRaw || 0)
    const dayCount = Number(dayCountRaw || 0)
    if (ipCount >= IP_MAX_PER_HOUR) return { allowed: false, reason: "Hourly rate limit reached (max 3 feedback reports/hour)." }
    if (dayCount >= GLOBAL_MAX_PER_DAY) return { allowed: false, reason: "Daily feedback capacity reached. Please try again tomorrow." }
    await Promise.all([
      env.RATE_LIMIT_KV.put(ipKey, String(ipCount + 1), { expirationTtl: 3660 }),
      env.RATE_LIMIT_KV.put(dayKey, String(dayCount + 1), { expirationTtl: 86500 }),
    ])
    return { allowed: true }
  }

  // Fallback in-isolate sliding window when KV is unbound.
  const cutoffIp = nowMs - IP_WINDOW_MS
  const hits = (memIpHits.get(ip) || []).filter(ts => ts > cutoffIp)
  if (hits.length >= IP_MAX_PER_HOUR) {
    return { allowed: false, reason: "Hourly rate limit reached (max 3 feedback reports/hour)." }
  }
  const cutoffDay = nowMs - GLOBAL_WINDOW_MS
  while (memGlobalHits.length && memGlobalHits[0] <= cutoffDay) memGlobalHits.shift()
  if (memGlobalHits.length >= GLOBAL_MAX_PER_DAY) {
    return { allowed: false, reason: "Daily feedback capacity reached. Please try again tomorrow." }
  }
  hits.push(nowMs)
  memIpHits.set(ip, hits)
  memGlobalHits.push(nowMs)
  return { allowed: true }
}

export function resetRateLimitsForTests() {
  memIpHits.clear()
  memGlobalHits.length = 0
  memDedup.clear()
}

function logEvent(event, fields = {}) {
  console.log(JSON.stringify({ service: "aviatorpilot-feedback-relay", event, ...fields }))
}

function jsonResponse(status, data) {
  return new Response(JSON.stringify(data), {
    status,
    headers: {
      "Content-Type": "application/json; charset=utf-8",
      "Cache-Control": "no-store",
      "X-Content-Type-Options": "nosniff",
    },
  })
}

function renderPhoneRelayHtml(repoFull) {
  return `<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
  <title>Send AviatorPilot Feedback</title>
  <style>
    :root { color-scheme: dark; }
    * { box-sizing: border-box; }
    body {
      margin: 0; padding: 20px 16px 40px; min-height: 100dvh;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      background: #0b1220; color: #e2e8f0; display: flex; justify-content: center;
    }
    main { width: 100%; max-width: 680px; display: grid; gap: 16px; align-content: start; }
    .card {
      background: #131e33; border: 1px solid rgba(148, 163, 184, 0.24);
      border-radius: 16px; padding: 20px; display: grid; gap: 12px;
    }
    h1 { margin: 0; font-size: 1.35rem; }
    h2 { margin: 0; font-size: 1.05rem; }
    p { margin: 0; color: #94a3b8; line-height: 1.5; font-size: 0.92rem; }
    .badge {
      display: inline-block; padding: 4px 10px; border-radius: 999px; font-size: 0.78rem; font-weight: 600;
      background: rgba(34, 197, 94, 0.16); border: 1px solid rgba(34, 197, 94, 0.4); color: #4ade80;
    }
    .meta { display: flex; flex-wrap: wrap; gap: 8px; }
    .chip {
      padding: 4px 10px; border-radius: 999px; font-size: 0.78rem;
      background: #1d2b44; border: 1px solid rgba(148, 163, 184, 0.22); color: #cbd5e1;
    }
    .btn {
      appearance: none; border: none; border-radius: 999px; padding: 14px 20px;
      font-size: 0.98rem; font-weight: 700; cursor: pointer; text-align: center; text-decoration: none;
      background: #38bdf8; color: #082f49;
    }
    .btn:disabled { opacity: 0.5; cursor: not-allowed; }
    .btn-secondary { background: #1e293b; color: #e2e8f0; border: 1px solid rgba(148, 163, 184, 0.3); }
    pre {
      margin: 0; padding: 12px; border-radius: 10px; max-height: 320px; overflow: auto;
      background: #090f1a; border: 1px solid rgba(148, 163, 184, 0.2);
      font-size: 0.78rem; line-height: 1.45; white-space: pre-wrap; word-break: break-word; color: #cbd5e1;
    }
    .status { padding: 12px 14px; border-radius: 12px; font-size: 0.9rem; line-height: 1.45; }
    .status.ok { background: rgba(34, 197, 94, 0.15); border: 1px solid rgba(34, 197, 94, 0.4); color: #86efac; }
    .status.err { background: rgba(239, 68, 68, 0.15); border: 1px solid rgba(239, 68, 68, 0.4); color: #fca5a5; }
    .hidden { display: none; }
    details summary { cursor: pointer; font-weight: 600; font-size: 0.9rem; color: #cbd5e1; }
  </style>
</head>
<body>
  <main>
    <div class="card">
      <div><span class="badge">No GitHub Login Needed · Privacy Scrubbed</span></div>
      <h1>Send AviatorPilot Feedback</h1>
      <p>Deliver your Stratosphere feedback and sanitized vehicle logs to <strong>${repoFull}</strong> using your phone's cellular or Wi-Fi connection.</p>
    </div>

    <div id="loading" class="card"><p>Reading prepared feedback report…</p></div>
    <div id="empty" class="card hidden">
      <h2>No feedback payload loaded</h2>
      <p>Open <strong>Stratosphere → Give Feedback</strong> on your comma device and tap <strong>Send from Phone (Cellular)</strong> to load your scrubbed vehicle report here.</p>
    </div>

    <div id="ready" class="card hidden">
      <h2 id="title"></h2>
      <div id="meta" class="meta"></div>
      <details>
        <summary>Inspect exact sanitized report</summary>
        <pre id="preview" style="margin-top:10px"></pre>
      </details>
      <div id="status" class="status hidden"></div>
      <button id="sendBtn" class="btn" type="button">Send Feedback to AviatorPilot</button>
      <a id="issueLink" class="btn btn-secondary hidden" target="_blank" rel="noopener noreferrer">View GitHub Issue</a>
    </div>
  </main>
  <script>
    (async () => {
      const $ = (id) => document.getElementById(id)
      const show = (id, on) => $(id).classList.toggle("hidden", !on)
      const setStatus = (cls, msg) => {
        const el = $("status")
        el.className = "status " + cls
        el.textContent = msg
        show("status", true)
      }

      function b64UrlToBytes(str) {
        const pad = "=".repeat((4 - (str.length % 4)) % 4)
        const b64 = (str + pad).replace(/-/g, "+").replace(/_/g, "/")
        const bin = atob(b64)
        const out = new Uint8Array(bin.length)
        for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i)
        return out
      }

      async function decodePayload() {
        const hash = (location.hash || "").replace(/^#/, "")
        const params = new URLSearchParams(hash)
        const encoded = params.get("p")
        if (!encoded) return null
        const bytes = b64UrlToBytes(encoded)
        if (typeof DecompressionStream === "function") {
          const ds = new DecompressionStream("deflate")
          const stream = new Blob([bytes]).stream().pipeThrough(ds)
          const text = await new Response(stream).text()
          return JSON.parse(text)
        }
        throw new Error("This browser does not support compressed phone relay links.")
      }

      try {
        const payload = await decodePayload()
        show("loading", false)
        if (!payload || !payload.title || !payload.body) {
          show("empty", true)
          return
        }
        $("title").textContent = payload.title
        const meta = $("meta")
        const tags = [payload.vehicle || "Unknown vehicle", payload.category, payload.severity]
        if (Array.isArray(payload.extraComments) && payload.extraComments.length) {
          tags.push("+" + payload.extraComments.length + " extended log attachment")
        }
        for (const t of tags) {
          if (!t) continue
          const span = document.createElement("span")
          span.className = "chip"
          span.textContent = t
          meta.appendChild(span)
        }
        const fullPreview = [payload.body, ...(payload.extraComments || [])].join("\\n\\n---\\n\\n")
        $("preview").textContent = fullPreview
        show("ready", true)

        $("sendBtn").addEventListener("click", async () => {
          const btn = $("sendBtn")
          btn.disabled = true
          btn.textContent = "Sending feedback & logs…"
          show("status", false)
          try {
            const res = await fetch("/v1/feedback", {
              method: "POST",
              headers: { "Content-Type": "application/json" },
              body: JSON.stringify(payload),
            })
            const data = await res.json().catch(() => ({}))
            if (!res.ok || !data.ok) {
              throw new Error(data.error || ("Relay returned HTTP " + res.status))
            }
            const note = data.duplicate
              ? ("Already delivered as GitHub Issue #" + data.issueNumber + "!")
              : ("Feedback posted as GitHub Issue #" + data.issueNumber + ". Thank you!")
            setStatus("ok", note)
            btn.textContent = "Sent!"
            if (data.issueUrl) {
              const link = $("issueLink")
              link.href = data.issueUrl
              link.textContent = "View GitHub Issue #" + data.issueNumber
              show("issueLink", true)
            }
          } catch (err) {
            setStatus("err", (err && err.message) ? err.message : "Could not reach relay. Make sure cellular or Wi-Fi internet is on and tap again.")
            btn.disabled = false
            btn.textContent = "Retry Send Feedback"
          }
        })
      } catch (err) {
        show("loading", false)
        show("ready", true)
        $("sendBtn").disabled = true
        setStatus("err", (err && err.message) ? err.message : "Could not decode feedback payload.")
      }
    })()
  </script>
</body>
</html>`
}

export async function handleRequest(request, env, { fetcher = fetch, nowMs = Date.now() } = {}) {
  const url = new URL(request.url)
  const repoFull = env.GITHUB_REPO || DEFAULT_REPO

  if (request.method === "GET" && url.pathname === "/health") {
    return jsonResponse(200, {
      ok: true,
      service: "aviatorpilot-feedback-relay",
      repo: repoFull,
      configured: Boolean(env.GITHUB_APP_ID && env.GITHUB_INSTALLATION_ID && env.GITHUB_APP_PRIVATE_KEY),
      supportsExtraComments: true,
      supportsPhoneRelay: true,
      supportsDedup: true,
    })
  }

  if (request.method === "GET" && url.pathname === "/submit") {
    return new Response(renderPhoneRelayHtml(repoFull), {
      status: 200,
      headers: {
        "Content-Type": "text/html; charset=utf-8",
        "Cache-Control": "no-store",
        "X-Content-Type-Options": "nosniff",
        "Referrer-Policy": "no-referrer",
        "Content-Security-Policy": "default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'",
      },
    })
  }

  if (request.method !== "POST" || url.pathname !== "/v1/feedback") {
    return jsonResponse(404, { error: "Not found" })
  }

  if (!env.GITHUB_APP_ID || !env.GITHUB_INSTALLATION_ID || !env.GITHUB_APP_PRIVATE_KEY) {
    return jsonResponse(503, { error: "Feedback relay is not configured yet." })
  }

  const ct = (request.headers.get("content-type") || "").toLowerCase()
  if (!ct.includes("application/json")) {
    return jsonResponse(415, { error: "Content-Type must be application/json." })
  }

  const rawText = await request.text()
  if (!rawText || new TextEncoder().encode(rawText).length > MAX_BODY_BYTES) {
    return jsonResponse(413, { error: "Feedback payload too large." })
  }

  let parsed
  try {
    parsed = JSON.parse(rawText)
  } catch {
    return jsonResponse(400, { error: "Malformed JSON." })
  }

  const validated = validateFeedbackPayload(parsed)
  if (validated.error) {
    logEvent("feedback_rejected", { status: 400, reason: validated.error })
    return jsonResponse(400, { error: validated.error })
  }

  // Idempotent dedup: safe when both phone-cellular relay and comma auto-outbox deliver the same report.
  if (validated.clientRequestId) {
    const existing = await getDedupRecord(env, validated.clientRequestId)
    if (existing?.issueUrl) {
      logEvent("feedback_dedup_hit", { status: 200, issueNumber: existing.issueNumber })
      return jsonResponse(200, {
        ok: true,
        duplicate: true,
        issueNumber: existing.issueNumber,
        issueUrl: existing.issueUrl,
        commentsPosted: existing.commentsPosted || 0,
      })
    }
  }

  const ip = request.headers.get("cf-connecting-ip") || request.headers.get("x-forwarded-for") || "unknown"
  const limit = await checkRateLimit(env, ip, nowMs)
  if (!limit.allowed) {
    logEvent("feedback_rate_limited", { status: 429 })
    return jsonResponse(429, { error: limit.reason })
  }

  try {
    const token = await mintInstallationToken(env, fetcher)
    const ghHeaders = {
      Authorization: `Bearer ${token}`,
      Accept: "application/vnd.github+json",
      "X-GitHub-Api-Version": "2022-11-28",
      "User-Agent": "AviatorPilot-Feedback-Relay/1.0",
      "Content-Type": "application/json",
    }
    const createRes = await fetcher(`https://api.github.com/repos/${repoFull}/issues`, {
      method: "POST",
      headers: ghHeaders,
      body: JSON.stringify({
        title: validated.title,
        body: validated.body,
        labels: validated.labels,
      }),
    })
    if (!createRes.ok) {
      logEvent("github_issue_failed", { status: 502, upstreamStatus: createRes.status })
      return jsonResponse(502, { error: `GitHub API refused issue creation (${createRes.status}).` })
    }
    const created = await createRes.json()

    let commentsPosted = 0
    for (const commentBody of validated.extraComments) {
      try {
        const cRes = await fetcher(`https://api.github.com/repos/${repoFull}/issues/${created.number}/comments`, {
          method: "POST",
          headers: ghHeaders,
          body: JSON.stringify({ body: commentBody }),
        })
        if (cRes.ok) commentsPosted += 1
        else logEvent("github_comment_failed", { issueNumber: created.number, upstreamStatus: cRes.status })
      } catch {
        logEvent("github_comment_error", { issueNumber: created.number })
      }
    }

    const resultPayload = {
      ok: true,
      issueNumber: created.number,
      issueUrl: created.html_url,
      commentsPosted,
    }
    if (validated.clientRequestId) {
      await saveDedupRecord(env, validated.clientRequestId, {
        issueNumber: created.number,
        issueUrl: created.html_url,
        commentsPosted,
      })
    }
    logEvent("feedback_created", {
      status: 201,
      issueNumber: created.number,
      commentsPosted,
      labels: validated.labels,
    })
    return jsonResponse(201, resultPayload)
  } catch (err) {
    logEvent("feedback_error", { status: 502, message: err?.message || "unknown" })
    return jsonResponse(502, { error: err?.message || "Failed to publish feedback issue." })
  }
}

export default {
  fetch(request, env) {
    return handleRequest(request, env)
  },
}
