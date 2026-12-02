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
    vehicleLabel() {
      const fp = this.ctx?.vehicle?.fingerprint
      if (!fp || fp === "Unknown") return "Vehicle not yet detected"
      return fp.replaceAll("_", " ").toLowerCase().replace(/\b\w/g, c => c.toUpperCase())
    },
    canSubmit() {
      return !this.submitting && this.title.trim().length >= 5 && this.description.trim().length >= 10
    },
    relayConfigured() {
      return this.ctx?.relayConfigured === true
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
  },
  methods: {
    async loadContext() {
      this.loading = true
      this.loadError = ""
      try {
        this.ctx = await requestJson("./api/feedback/context")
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
        routeId: this.routeId.trim(),
        includeDiagnostics: this.includeDiagnostics,
        includeFirmware: this.includeFirmware,
        includeDriveSummary: this.includeDriveSummary,
        includeLogs: this.includeLogs,
        mode,
      }
    },
    useSuggestedRoute() {
      if (this.ctx?.suggestedRouteId) this.routeId = this.ctx.suggestedRouteId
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
      try {
        const result = await requestJson("./api/feedback/submit", {
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("relay")),
          },
        })
        this.previewData = result
        if (result.ok && result.issueUrl) {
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
    async copyReport() {
      if (!this.canSubmit) {
        this.actionError = "Add a short summary and description before copying the report."
        return
      }
      this.actionError = ""
      try {
        const data = await requestJson("./api/feedback/submit", {
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(this.buildPayload("preview")),
          },
        })
        this.previewData = data
        if (navigator.clipboard?.writeText) {
          await navigator.clipboard.writeText(data.markdown)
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
          <p class="gx-note">Share car-specific driving feedback &amp; sanitized logs directly with AviatorPilot.</p>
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
              <p class="gx-note">Your vehicle diagnostics and sanitized logs are attached so AviatorPilot can be tuned for your car.</p>
            </div>
          </div>
          <div class="gx-feedback__actions">
            <a class="gx-btn gx-feedback__btn-wide" :href="submitResult.issueUrl" target="_blank" rel="noopener noreferrer">
              <i class="bi bi-box-arrow-up-right" aria-hidden="true"></i> View Issue #{{ submitResult.issueNumber }}
            </a>
            <a class="gx-btn gx-btn--tonal gx-feedback__btn-wide" href="./api/feedback/bundle" download>
              <i class="bi bi-file-earmark-zip" aria-hidden="true"></i> Download Full Log Archive (.json.gz)
            </a>
            <button type="button" class="gx-btn gx-btn--tonal gx-feedback__btn-wide" @click="resetForm">Send another</button>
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

          <div class="gx-feedback__field">
            <div class="gx-feedback__label-row">
              <label class="gx-feedback__label" for="fb-route">Comma Connect route ID (optional)</label>
              <button v-if="ctx.suggestedRouteId && !routeId" type="button" class="gx-btn gx-btn--tonal gx-feedback__mini-btn" @click="useSuggestedRoute">
                Use latest ({{ ctx.suggestedRouteId }})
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
              <input type="checkbox" v-model="includeDriveSummary" :disabled="!ctx.hasLatestDrive" />
              <span><strong>Latest drive telemetry summary</strong> ({{ ctx.hasLatestDrive ? 'curve match %, lane bias/spread, steering lag, fault counts — no GPS' : 'no cached drive review yet' }})</span>
            </label>
            <label class="gx-feedback__check">
              <input type="checkbox" v-model="includeLogs" />
              <span><strong>Sanitized logs &amp; crash tracebacks</strong> ({{ logSummaryText }})</span>
            </label>
          </div>

          <div class="gx-feedback__actions">
            <button v-if="relayConfigured" type="submit" class="gx-btn gx-feedback__btn-wide" :disabled="!canSubmit">
              <i class="bi bi-send-fill" aria-hidden="true"></i>
              {{ submitting ? 'Sending feedback & logs…' : 'Send Feedback to GitHub' }}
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
            <a class="gx-btn gx-btn--tonal gx-feedback__btn-wide" href="./api/feedback/bundle" download>
              <i class="bi bi-file-earmark-zip" aria-hidden="true"></i> Download Full Log Archive
            </a>
          </div>

          <p v-if="!relayConfigured" class="gx-note">
            One-tap GitHub Issue relay is ready to connect once the Cloudflare Worker URL is deployed. Meanwhile, <strong>Open Pre-Filled on GitHub</strong> and <strong>Copy Report</strong> work right away with all sanitized diagnostics &amp; logs included.
          </p>
        </form>

        <section v-if="previewOpen && previewData" class="gx-card gx-feedback__preview" aria-label="Feedback report preview">
          <div class="gx-feedback__vehicle-head">
            <div>
              <p class="gx-feedback__eyebrow">EXACT REPORT PREVIEW</p>
              <h3>{{ previewData.title }}</h3>
              <p class="gx-note">{{ (previewData.byteSize / 1024).toFixed(1) }} KB · Labels: {{ previewData.labels.join(", ") }}</p>
            </div>
            <button type="button" class="gx-btn gx-btn--tonal" @click="previewOpen = false">Close</button>
          </div>
          <pre class="gx-feedback__pre">{{ previewData.markdown }}</pre>
        </section>
      </template>
    </div>
  `,
}
