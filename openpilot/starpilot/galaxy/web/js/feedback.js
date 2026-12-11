import { GxState } from "./state.js"
import { GxNotice } from "./notice.js"
import { requestJson } from "./startup.js"

const DEFAULT_CATEGORIES = [
  { id: "steering", label: "Steering & Curves", icon: "bi-sign-turn-right" },
  { id: "braking", label: "Braking & Gas", icon: "bi-speedometer2" },
  { id: "lane-centering", label: "Lane Centering", icon: "bi-signpost-split" },
  { id: "model", label: "Driving Model", icon: "bi-cpu" },
  { id: "bug", label: "Bug / Crash", icon: "bi-bug" },
  { id: "ui-stratosphere", label: "UI & Stratosphere", icon: "bi-window" },
  { id: "car-support", label: "Car / EPS Support", icon: "bi-car-front" },
]

const CATEGORY_ICONS = Object.fromEntries(DEFAULT_CATEGORIES.map(c => [c.id, c.icon]))

const DEFAULT_SEVERITIES = [
  { id: "minor", label: "Minor tweak" },
  { id: "annoying", label: "Annoying" },
  { id: "major", label: "Major issue" },
  { id: "safety", label: "Safety concern" },
]

export const FeedbackPage = {
  name: "FeedbackPage",
  components: { GxState, GxNotice },
  props: {
    mode: { type: String, required: true },
    unauthorized: { type: Function, required: true },
  },
  data: () => ({
    loading: false,
    loadError: "",
    ctx: null,
    category: "steering",
    severity: "annoying",
    title: "",
    conditions: "",
    description: "",
    selectedDriveId: "latest",
    routeId: "",
    includeDiagnostics: true,
    includeFirmware: true,
    includeDriveSummary: true,
    includeLogs: true,
    previewOpen: false,
    previewLoading: false,
    previewData: null,
    submitting: false,
    submitResult: null,
    queuedResult: null,
    flushingOutbox: false,
    actionError: "",
    actionNotice: "",
    copied: false,
  }),
  mounted() {
    if (this.mode === "local") this.loadContext()
  },
  computed: {
    categories() {
      const list = this.ctx?.categories || DEFAULT_CATEGORIES
      return list.map(item => ({ ...item, icon: CATEGORY_ICONS[item.id] || "bi-chat-square-text" }))
    },
    severities() {
      return this.ctx?.severities || DEFAULT_SEVERITIES
    },
    recentDrives() {
      return Array.isArray(this.ctx?.recentDrives) ? this.ctx.recentDrives : []
    },
    outbox() {
      return this.ctx?.outbox || { queued: [], delivered: [] }
    },
    hasOutboxItems() {
      return (this.outbox.queued?.length || 0) > 0 || (this.outbox.delivered?.length || 0) > 0
    },
    vehicleLabel() {
      const fp = this.ctx?.vehicle?.fingerprint
      if (!fp || fp === "Unknown") return "Vehicle not yet detected"
      return fp.replaceAll("_", " ").toLowerCase().replace(/\b\w/g, c => c.toUpperCase())
    },
    suggestedRouteForButton() {
      if (this.selectedDriveId && !["latest", "none"].includes(this.selectedDriveId)) return this.selectedDriveId
      return this.ctx?.suggestedRouteId || this.recentDrives[0]?.routeId || ""
    },
    bundleDownloadHref() {
      if (this.selectedDriveId && !["latest", "none"].includes(this.selectedDriveId)) {
        return `./api/feedback/bundle?drive=${encodeURIComponent(this.selectedDriveId)}`
      }
      return "./api/feedback/bundle"
    },
    canSubmit() {
      return !this.submitting && this.title.trim().length >= 5 && this.description.trim().length >= 10
    },
    relayConfigured() {
      return this.ctx?.relayConfigured === true
    },
    driveCheckboxEnabled() {
      if (this.selectedDriveId === "none") return false
      return this.ctx?.hasLatestDrive || this.recentDrives.length > 0
    },
    logSummaryText() {
      const stats = this.ctx?.logStats
      if (!stats) return "Sanitized system & crash logs"
      const parts = []
      parts.push(`${stats.swaglogLines} system log ${stats.swaglogLines === 1 ? "line" : "lines"}`)
      parts.push(`${stats.crashCount} crash ${stats.crashCount === 1 ? "log" : "logs"}`)
      if (stats.autotuneEvents > 0) parts.push(`${stats.autotuneEvents} auto-tune ${stats.autotuneEvents === 1 ? "event" : "events"}`)
      return parts.join(" · ")
    },
    previewCombinedText() {
      if (!this.previewData) return ""
      const extras = Array.isArray(this.previewData.extraComments) ? this.previewData.extraComments : []
      return [this.previewData.markdown, ...extras].filter(Boolean).join("\n\n---\n\n")
    },
  },
  methods: {
    async loadContext() {
      this.loading = true
      this.loadError = ""
      try {
        this.ctx = await requestJson("./api/feedback/context", { timeout: 20000 })
      } catch (err) {
        if (err.status === 401 || ["access_unavailable", "setup_required"].includes(err.code)) this.unauthorized()
        else this.loadError = err.message || "Could not load vehicle diagnostics for feedback."
      } finally {
        this.loading = false
      }
    },
    buildPayload(mode) {
      return {
        category: this.category,
        severity: this.severity,
        title: this.title.trim(),
        conditions: this.conditions.trim(),
        description: this.description.trim(),
        selectedDriveId: this.includeDriveSummary ? this.selectedDriveId : "none",
        routeId: this.routeId.trim(),
        includeDiagnostics: this.includeDiagnostics,
        includeFirmware: this.includeFirmware,
        includeDriveSummary: this.includeDriveSummary && this.selectedDriveId !== "none",
        includeLogs: this.includeLogs,
        mode,
      }
    },
    useSuggestedRoute() {
      if (this.suggestedRouteForButton) this.routeId = this.suggestedRouteForButton
    },
    applyOutbox(outbox) {
      if (outbox && this.ctx) this.ctx = { ...this.ctx, outbox }
    },
    async togglePreview() {
      if (this.previewOpen) {
        this.previewOpen = false
        return
      }
      if (!this.canSubmit) {
        this.actionError = "Add a short summary (5+ chars) and description (10+ chars) to preview the exact report."
        return
      }
      this.previewLoading = true
      this.actionError = ""
      try {
        this.previewData = await requestJson("./api/feedback/submit", {
          timeout: 45000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("preview")),
          },
        })
        this.previewOpen = true
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not generate report preview."
      } finally {
        this.previewLoading = false
      }
    },
    async submitFeedback() {
      if (!this.canSubmit) return
      this.submitting = true
      this.actionError = ""
      this.actionNotice = ""
      this.submitResult = null
      this.queuedResult = null
      try {
        const result = await requestJson("./api/feedback/submit", {
          timeout: 60000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("relay")),
          },
        })
        this.previewData = result
        if (result.outbox) this.applyOutbox(result.outbox)
        if (result.ok && result.queued) {
          this.queuedResult = result
          this.actionNotice = result.notice || "Device is offline — saved to Outbox for automatic upload."
        } else if (result.ok && result.issueUrl) {
          this.submitResult = result
          this.actionNotice = `Feedback submitted as GitHub Issue #${result.issueNumber}. Thank you!`
        } else {
          this.actionError = result.error || "Could not submit via relay — use Copy Report or Open on GitHub below."
        }
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not submit feedback."
      } finally {
        this.submitting = false
      }
    },
    async flushOutbox() {
      if (this.flushingOutbox) return
      this.flushingOutbox = true
      this.actionError = ""
      this.actionNotice = ""
      try {
        const res = await requestJson("./api/feedback/outbox/flush", {
          timeout: 45000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({}),
          },
        })
        if (res.outbox) this.applyOutbox(res.outbox)
        if (res.deliveredCount > 0) {
          const latest = res.deliveredNow?.[0]
          if (latest && this.queuedResult?.queueId === latest.id) {
            this.queuedResult = null
            this.submitResult = latest
          }
          this.actionNotice = `Uploaded ${res.deliveredCount} queued ${res.deliveredCount === 1 ? "report" : "reports"} to GitHub!`
        } else if (res.outbox?.queued?.length) {
          this.actionError = res.outbox.queued[0].lastError || "Device is still offline — queued reports will upload automatically once Wi-Fi reconnects."
        }
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not retry queued feedback."
      } finally {
        this.flushingOutbox = false
      }
    },
    async removeQueuedItem(id) {
      this.actionError = ""
      try {
        const res = await requestJson("./api/feedback/outbox/delete", {
          timeout: 15000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ id }),
          },
        })
        if (res.outbox) this.applyOutbox(res.outbox)
        if (this.queuedResult?.queueId === id) this.queuedResult = null
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not remove queued item."
      }
    },
    async copyReport() {
      if (!this.canSubmit) {
        this.actionError = "Add a short summary and description before copying the report."
        return
      }
      this.actionError = ""
      try {
        const data = await requestJson("./api/feedback/submit", {
          timeout: 45000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("preview")),
          },
        })
        this.previewData = data
        const fullText = [data.markdown, ...(data.extraComments || [])].filter(Boolean).join("\n\n---\n\n")
        if (navigator.clipboard?.writeText) {
          await navigator.clipboard.writeText(fullText)
          this.copied = true
          this.actionNotice = "Copied sanitized report & logs to clipboard."
          setTimeout(() => { this.copied = false }, 2500)
        } else {
          this.previewOpen = true
          this.actionNotice = "Clipboard unavailable — select and copy from the preview below."
        }
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not generate report."
      }
    },
    async openOnGitHub() {
      if (!this.canSubmit) {
        this.actionError = "Add a short summary and description first."
        return
      }
      this.actionError = ""
      try {
        const data = await requestJson("./api/feedback/submit", {
          timeout: 45000,
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("preview")),
          },
        })
        this.previewData = data
        if (data.githubNewIssueUrl) window.open(data.githubNewIssueUrl, "_blank", "noopener,noreferrer")
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not build GitHub issue link."
      }
    },
    resetForm() {
      this.title = ""
      this.conditions = ""
      this.description = ""
      this.routeId = ""
      this.submitResult = null
      this.queuedResult = null
      this.previewData = null
      this.previewOpen = false
      this.actionError = ""
      this.actionNotice = ""
    },
  },
  template: `
    <div class="gx-view gx-feedback">
      <header class="gx-page-header gx-settings__header">
        <div>
          <h2>Give Feedback</h2>
          <p class="gx-note">Share car-specific driving feedback &amp; sanitized logs directly with AviatorPilot — no SSH, ADB, or GitHub login required.</p>
        </div>
      </header>

      <GxState v-if="mode !== 'local'">Connect to your comma device to attach vehicle diagnostics and send feedback.</GxState>
      <GxState v-else-if="loading && !ctx" loading>Collecting sanitized vehicle &amp; log context…</GxState>
      <GxNotice v-else-if="loadError" tone="danger">{{ loadError }}</GxNotice>

      <template v-else-if="ctx">
        <section class="gx-card gx-feedback__vehicle" aria-label="Detected vehicle and privacy guard">
          <div class="gx-feedback__vehicle-head">
            <div>
              <p class="gx-feedback__eyebrow">DETECTED VEHICLE &amp; BUILD</p>
              <h3>{{ vehicleLabel }}</h3>
              <p class="gx-note gx-feedback__vehicle-meta">
                <code>{{ ctx.vehicle.fingerprint }}</code>
                · {{ ctx.software.branch }} @ <code>{{ ctx.software.commit }}</code>
                · Model <code>{{ ctx.software.activeModel }}</code>
                <template v-if="ctx.tuning.fordControllerMode"> · {{ ctx.tuning.fordControllerMode }}</template>
              </p>
            </div>
            <span class="gx-feedback__privacy-pill">
              <i class="bi bi-shield-check" aria-hidden="true"></i> Privacy Scrubbed
            </span>
          </div>
          <p class="gx-feedback__privacy-note">
            <strong>Never sent:</strong> {{ ctx.privacyRedacted.join(" · ") }}.
            No GitHub login or password is stored on your device.
          </p>
        </section>

        <GxNotice v-if="actionError" tone="danger">{{ actionError }}</GxNotice>
        <GxNotice v-if="actionNotice" tone="success">{{ actionNotice }}</GxNotice>

        <section v-if="submitResult?.issueUrl" class="gx-card gx-feedback__success" role="status">
          <div class="gx-feedback__success-head">
            <i class="bi bi-check-circle-fill" aria-hidden="true"></i>
            <div>
              <h3>Feedback posted to GitHub (#{{ submitResult.issueNumber }})</h3>
              <p class="gx-note">
                Your vehicle diagnostics, drive telemetry, and sanitized logs
                <template v-if="submitResult.commentsPosted > 0">(+ extended log comment)</template>
                are attached so AviatorPilot can be tuned for your car.
              </p>
            </div>
          </div>
          <div class="gx-feedback__actions">
            <a class="gx-btn gx-feedback__btn-wide" :href="submitResult.issueUrl" target="_blank" rel="noopener noreferrer">
              <i class="bi bi-box-arrow-up-right" aria-hidden="true"></i> View Issue #{{ submitResult.issueNumber }}
            </a>
            <a class="gx-btn gx-btn--tonal gx-feedback__btn-wide" :href="bundleDownloadHref" download>
              <i class="bi bi-file-earmark-zip" aria-hidden="true"></i> Download Full Log Archive (.json.gz)
            </a>
            <button type="button" class="gx-btn gx-btn--tonal gx-feedback__btn-wide" @click="resetForm">Send another</button>
          </div>
        </section>

        <section v-else-if="queuedResult" class="gx-card gx-feedback__queued" role="status">
          <div class="gx-feedback__queued-head">
            <i class="bi bi-cloud-arrow-up-fill" aria-hidden="true"></i>
            <div>
              <h3>Saved to Outbox — Waiting for Wi-Fi</h3>
              <p class="gx-note">
                Your comma device appears offline right now. Your scrubbed report and logs are safely queued on-device and will upload automatically the next time Wi-Fi/LTE connects — or send right now using your phone's cellular data (no duplicate issue will be created).
              </p>
            </div>
          </div>
          <div class="gx-feedback__actions">
            <a v-if="queuedResult.phoneRelayUrl" class="gx-btn gx-feedback__btn-wide"
              :href="queuedResult.phoneRelayUrl" target="_blank" rel="noopener noreferrer">
              <i class="bi bi-phone-fill" aria-hidden="true"></i> Send Now from Phone (Cellular)
            </a>
            <button type="button" class="gx-btn gx-btn--tonal gx-feedback__btn-wide" :disabled="flushingOutbox" @click="flushOutbox">
              <i class="bi bi-arrow-repeat" aria-hidden="true"></i>
              {{ flushingOutbox ? 'Retrying…' : 'Retry from Comma Now' }}
            </button>
            <a class="gx-btn gx-btn--tonal" :href="bundleDownloadHref" download>
              <i class="bi bi-file-earmark-zip" aria-hidden="true"></i> Log Archive
            </a>
            <button type="button" class="gx-btn gx-btn--tonal" @click="resetForm">New Report</button>
          </div>
        </section>

        <form v-else class="gx-card gx-feedback__form" @submit.prevent="submitFeedback">
          <div class="gx-feedback__field">
            <label class="gx-feedback__label">Category</label>
            <div class="gx-feedback__chips" role="radiogroup" aria-label="Feedback category">
              <button v-for="cat in categories" :key="cat.id" type="button"
                class="gx-chip" :aria-pressed="category === cat.id" @click="category = cat.id">
                <i class="bi" :class="cat.icon" aria-hidden="true"></i> {{ cat.label }}
              </button>
            </div>
          </div>

          <div class="gx-feedback__field">
            <label class="gx-feedback__label">Severity</label>
            <div class="gx-feedback__chips" role="radiogroup" aria-label="Feedback severity">
              <button v-for="sev in severities" :key="sev.id" type="button"
                class="gx-chip" :class="'gx-feedback__sev--' + sev.id"
                :aria-pressed="severity === sev.id" @click="severity = sev.id">
                {{ sev.label }}
              </button>
            </div>
          </div>

          <div class="gx-feedback__field">
            <label class="gx-feedback__label" for="fb-title">Short summary *</label>
            <input id="fb-title" v-model="title" class="gx-field" type="text" maxlength="120" required
              placeholder="e.g. Slight understeer on 45 mph highway ramps, or brakes hesitate at red lights" />
          </div>

          <div class="gx-feedback__field">
            <label class="gx-feedback__label" for="fb-conditions">Road &amp; speed conditions</label>
            <input id="fb-conditions" v-model="conditions" class="gx-field" type="text" maxlength="400"
              placeholder="e.g. 55 mph two-lane curve, dry pavement, faded right lane line" />
          </div>

          <div class="gx-feedback__field">
            <label class="gx-feedback__label" for="fb-description">What happened vs. what you expected? *</label>
            <textarea id="fb-description" v-model="description" class="gx-field gx-feedback__textarea" rows="5" maxlength="3000" required
              placeholder="Describe the steering, braking, lane-centering, or UI behavior in as much detail as possible."></textarea>
          </div>

          <div v-if="recentDrives.length > 0 || ctx.hasLatestDrive" class="gx-feedback__field">
            <label class="gx-feedback__label" for="fb-drive">Drive to analyze &amp; attach telemetry from</label>
            <select id="fb-drive" v-model="selectedDriveId" class="gx-field">
              <option value="latest">Latest analyzed drive{{ ctx.suggestedRouteId ? ' (' + ctx.suggestedRouteId + ')' : '' }}</option>
              <option v-for="drv in recentDrives" :key="drv.routeId" :value="drv.routeId">
                {{ drv.label }}
              </option>
              <option value="none">None (skip drive telemetry)</option>
            </select>
          </div>

          <div class="gx-feedback__field">
            <div class="gx-feedback__label-row">
              <label class="gx-feedback__label" for="fb-route">Comma Connect route ID (optional)</label>
              <button v-if="suggestedRouteForButton && routeId !== suggestedRouteForButton" type="button"
                class="gx-btn gx-btn--tonal gx-feedback__mini-btn" @click="useSuggestedRoute">
                Use {{ selectedDriveId && !['latest', 'none'].includes(selectedDriveId) ? 'selected' : 'latest' }} ({{ suggestedRouteForButton }})
              </button>
            </div>
            <input id="fb-route" v-model="routeId" class="gx-field" type="text" maxlength="80"
              placeholder="Optional — only included if you type or tap above" />
          </div>

          <div class="gx-feedback__attachments" role="group" aria-labelledby="fb-attach-title">
            <div id="fb-attach-title" class="gx-feedback__attachments-title">Automatically attached diagnostics &amp; logs</div>
            <label class="gx-feedback__check">
              <input type="checkbox" v-model="includeDiagnostics" />
              <span><strong>Vehicle specs, active sliders &amp; mount calibration</strong> (CarParams, controller mode, model, learned camera/radar offsets)</span>
            </label>
            <label class="gx-feedback__check">
              <input type="checkbox" v-model="includeFirmware" />
              <span><strong>Sanitized ECU firmware versions</strong> ({{ ctx.ecuFirmwareCount }} modules: EPS/PSCM, radar, camera, ABS — no VIN)</span>
            </label>
            <label class="gx-feedback__check">
              <input type="checkbox" v-model="includeDriveSummary" :disabled="!driveCheckboxEnabled" />
              <span><strong>Drive telemetry analysis</strong> ({{ driveCheckboxEnabled ? 'curve match %, lane bias/spread, steering lag, fault counts &amp; route auto-tune events — no GPS' : 'no saved drive selected' }})</span>
            </label>
            <label class="gx-feedback__check">
              <input type="checkbox" v-model="includeLogs" />
              <span><strong>Sanitized logs &amp; crash tracebacks</strong> ({{ logSummaryText }} + automatic extended log comment)</span>
            </label>
          </div>

          <div class="gx-feedback__actions">
            <button v-if="relayConfigured" type="submit" class="gx-btn gx-feedback__btn-wide" :disabled="!canSubmit">
              <i class="bi bi-send-fill" aria-hidden="true"></i>
              {{ submitting ? 'Analyzing drive & sending…' : 'Send Feedback to GitHub' }}
            </button>
            <button type="button" class="gx-btn gx-feedback__btn-wide" :class="{ 'gx-btn--tonal': relayConfigured }" :disabled="!canSubmit" @click="openOnGitHub">
              <i class="bi bi-github" aria-hidden="true"></i> Open Pre-Filled on GitHub
            </button>
            <button type="button" class="gx-btn gx-btn--tonal" :disabled="!canSubmit" @click="copyReport">
              <i class="bi" :class="copied ? 'bi-check2' : 'bi-clipboard'" aria-hidden="true"></i>
              {{ copied ? 'Copied!' : 'Copy Report' }}
            </button>
            <button type="button" class="gx-btn gx-btn--tonal" :disabled="!canSubmit || previewLoading" @click="togglePreview">
              <i class="bi bi-eye" aria-hidden="true"></i>
              {{ previewLoading ? 'Building…' : previewOpen ? 'Hide Preview' : 'Preview Exact Report' }}
            </button>
            <a class="gx-btn gx-btn--tonal gx-feedback__btn-wide" :href="bundleDownloadHref" download>
              <i class="bi bi-file-earmark-zip" aria-hidden="true"></i> Download Full Log Archive
            </a>
          </div>

          <p v-if="!relayConfigured" class="gx-note">
            One-tap GitHub Issue relay is ready to connect once the Cloudflare Worker URL is deployed. Meanwhile, <strong>Open Pre-Filled on GitHub</strong> and <strong>Copy Report</strong> work right away with all sanitized diagnostics &amp; logs included.
          </p>
        </form>

        <section v-if="hasOutboxItems" class="gx-card gx-feedback__outbox" aria-label="Queued and recent feedback">
          <div class="gx-feedback__vehicle-head">
            <div>
              <p class="gx-feedback__eyebrow">OUTBOX &amp; RECENT SUBMISSIONS</p>
              <h3>{{ outbox.queued.length ? outbox.queued.length + ' waiting for Wi-Fi' : 'Recently sent from this device' }}</h3>
            </div>
            <button v-if="outbox.queued.length" type="button" class="gx-btn gx-btn--tonal gx-feedback__mini-btn"
              :disabled="flushingOutbox" @click="flushOutbox">
              <i class="bi bi-arrow-repeat" aria-hidden="true"></i>
              {{ flushingOutbox ? 'Sending…' : 'Retry All Now' }}
            </button>
          </div>

          <div v-if="outbox.queued.length" class="gx-feedback__outbox-list">
            <div v-for="item in outbox.queued" :key="item.id" class="gx-feedback__outbox-row gx-feedback__outbox-row--queued">
              <div class="gx-feedback__outbox-copy">
                <strong>{{ item.title }}</strong>
                <span class="gx-note">Queued · {{ (item.byteSize / 1024).toFixed(1) }} KB · auto-sends on Wi-Fi</span>
              </div>
              <div class="gx-feedback__outbox-btns">
                <a v-if="item.phoneRelayUrl" class="gx-btn gx-feedback__mini-btn" :href="item.phoneRelayUrl" target="_blank" rel="noopener noreferrer">
                  <i class="bi bi-phone" aria-hidden="true"></i> Phone Relay
                </a>
                <button type="button" class="gx-btn gx-btn--tonal gx-feedback__mini-btn" @click="removeQueuedItem(item.id)">Remove</button>
              </div>
            </div>
          </div>

          <div v-if="outbox.delivered.length" class="gx-feedback__outbox-list">
            <div v-for="item in outbox.delivered.slice(0, 5)" :key="item.id" class="gx-feedback__outbox-row">
              <div class="gx-feedback__outbox-copy">
                <strong>{{ item.title }}</strong>
                <span class="gx-note">Sent · Issue #{{ item.issueNumber }}<template v-if="item.commentsPosted"> · +extended logs</template></span>
              </div>
              <a class="gx-btn gx-btn--tonal gx-feedback__mini-btn" :href="item.issueUrl" target="_blank" rel="noopener noreferrer">
                View #{{ item.issueNumber }}
              </a>
            </div>
          </div>
        </section>

        <section v-if="previewOpen && previewData" class="gx-card gx-feedback__preview" aria-label="Feedback report preview">
          <div class="gx-feedback__vehicle-head">
            <div>
              <p class="gx-feedback__eyebrow">EXACT REPORT PREVIEW</p>
              <h3>{{ previewData.title }}</h3>
              <p class="gx-note">
                {{ (previewData.byteSize / 1024).toFixed(1) }} KB
                <template v-if="previewData.extraComments?.length"> · +{{ previewData.extraComments.length }} extended log comment</template>
                · Labels: {{ previewData.labels.join(", ") }}
              </p>
            </div>
            <div class="gx-feedback__outbox-btns">
              <a v-if="previewData.phoneRelayUrl" class="gx-btn gx-btn--tonal gx-feedback__mini-btn"
                :href="previewData.phoneRelayUrl" target="_blank" rel="noopener noreferrer">
                <i class="bi bi-phone" aria-hidden="true"></i> Send via Phone
              </a>
              <button type="button" class="gx-btn gx-btn--tonal gx-feedback__mini-btn" @click="previewOpen = false">Close</button>
            </div>
          </div>
          <pre class="gx-feedback__pre">{{ previewCombinedText }}</pre>
        </section>
      </template>
    </div>
  `,
}
