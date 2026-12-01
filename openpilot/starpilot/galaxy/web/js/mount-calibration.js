import { GxDialog } from "./dialog.js"
import { GxNotice } from "./notice.js"
import { requestJson } from "./startup.js"
import { connectionError } from "./polling.js"

function formatSigned(value, digits, unit) {
  if (typeof value !== "number" || !Number.isFinite(value)) return "—"
  const sign = value > 0 ? "+" : ""
  return `${sign}${value.toFixed(digits)} ${unit}`
}

function progressInfo(part) {
  if (!part) return { label: "Waiting", percent: 0, tone: "neutral", detail: "No samples yet" }
  const samples = Number(part.samples) || 0
  const warmup = Number(part.warmupSamples) || 40
  const full = Number(part.fullSamples) || 80
  const blend = Number(part.blendPercent) || 0
  if (blend >= 99.9) {
    return { label: "Active · 100%", percent: 100, tone: "good", detail: `${samples} samples learned` }
  }
  if (blend > 0) {
    return { label: `Blending · ${Math.round(blend)}%`, percent: Math.min(100, Math.round(samples / full * 100)), tone: "good", detail: `${samples} / ${full} samples` }
  }
  if (samples > 0) {
    return { label: `Warming up · ${samples}/${warmup}`, percent: Math.min(99, Math.round(samples / full * 100)), tone: "warn", detail: `Starts applying at ${warmup} samples` }
  }
  return { label: "Learning on next drive", percent: 0, tone: "neutral", detail: `Needs ${warmup} clean samples` }
}

export const MountCalibrationCard = {
  name: "MountCalibrationCard",
  components: { GxDialog, GxNotice },
  props: {
    mode: { type: String, required: true },
    unauthorized: { type: Function, required: true },
  },
  data: () => ({
    data: null,
    loading: false,
    error: "",
    notice: "",
    confirmOpen: false,
    resetting: false,
    controller: null,
  }),
  mounted() {
    if (this.mode === "local") this.load()
  },
  beforeUnmount() {
    this.controller?.abort()
    this.controller = null
  },
  watch: {
    mode(next) {
      if (next === "local") this.load()
    },
  },
  computed: {
    parked() { return this.data?.parked === true },
    radarAlign() { return progressInfo(this.data?.radarAlignment) },
    cameraMount() { return progressInfo(this.data?.cameraMount) },
    hoodDistance() { return progressInfo(this.data?.radarToCamera) },
    cameraSummary() {
      const c = this.data?.cameraMount
      if (!c || !c.samples) return "0.0 cm"
      const val = c.blendPercent > 0 ? c.effectiveYOffsetCm : c.yOffsetCm
      const dir = Math.abs(val) < 0.2 ? "centered" : val > 0 ? "right of center" : "left of center"
      return `${formatSigned(val, 1, "cm")} (${dir})`
    },
    radarSummary() {
      const r = this.data?.radarAlignment
      if (!r || !r.samples) return "0.0 cm · 0.00°"
      return `${formatSigned(r.yOffsetCm, 1, "cm")} · ${formatSigned(r.yawDeg, 2, "°")}`
    },
    hoodSummary() {
      const h = this.data?.radarToCamera
      if (!h) return "1.52 m"
      const m = h.blendPercent > 0 ? h.effectiveM : h.learnedM
      return `${Number(m).toFixed(2)} m`
    },
  },
  methods: {
    async load() {
      if (this.mode !== "local") return
      this.controller?.abort()
      const controller = new AbortController()
      this.controller = controller
      this.loading = true
      try {
        const res = await requestJson("./api/mount-calibration", { request: { signal: controller.signal } })
        if (this.controller !== controller) return
        this.data = res
        this.error = ""
      } catch (err) {
        if (controller.signal.aborted) return
        if (err?.status === 401) this.unauthorized()
        else this.error = connectionError(err, "Could not load mount & radar calibration.")
      } finally {
        if (this.controller === controller) {
          this.controller = null
          this.loading = false
        }
      }
    },
    async confirmReset() {
      if (this.resetting || !this.parked) return
      this.resetting = true
      this.error = ""
      this.notice = ""
      try {
        const res = await requestJson("./api/mount-calibration/reset", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ confirmed: true }),
        })
        this.data = res
        this.confirmOpen = false
        this.notice = "Mount & radar calibration cleared. Your next drives will learn fresh offsets automatically."
      } catch (err) {
        if (err?.status === 401) this.unauthorized()
        else this.error = err?.message || "Could not reset mount calibration."
      } finally {
        this.resetting = false
      }
    },
  },
  template: `
    <section v-if="mode === 'local'" class="gx-card gx-mount-cal" aria-labelledby="mount-cal-title">
      <GxDialog v-if="confirmOpen" labelledby="mount-cal-reset-title" @close="confirmOpen = false">
        <h3 id="mount-cal-reset-title">Reset auto mount &amp; radar calibration?</h3>
        <p>This clears your learned windshield mount offset, radar alignment, and hood distance so AviatorPilot learns fresh on your next drives. Useful if you move your mount or replace a windshield.</p>
        <div class="gx-dialog__actions">
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="resetting" @click="confirmOpen = false">Cancel</button>
          <button type="button" class="gx-btn" :disabled="resetting || !parked" @click="confirmReset">{{ resetting ? 'Resetting…' : 'Reset calibration' }}</button>
        </div>
      </GxDialog>
      <div class="gx-tuner__section-heading">
        <div>
          <p class="gx-tuner__eyebrow">UNIVERSAL AUTO-CALIBRATION</p>
          <h3 id="mount-cal-title">Auto Mount &amp; Radar Calibration</h3>
          <p>Automatically learns your off-center windshield mount, radar alignment, and hood distance while you drive — no remounting required.</p>
        </div>
        <div class="gx-actions">
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="loading" @click="load"><i class="bi bi-arrow-clockwise" aria-hidden="true"></i>Refresh</button>
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="!parked || resetting || !data?.hasData" @click="confirmOpen = true"><i class="bi bi-arrow-counterclockwise" aria-hidden="true"></i>Reset</button>
        </div>
      </div>
      <GxNotice v-if="error" tone="danger">{{ error }}</GxNotice>
      <GxNotice v-if="notice" tone="success">{{ notice }}</GxNotice>
      <div v-if="data" class="gx-mount-cal__grid">
        <article class="gx-mount-cal__tile" :data-tone="radarAlign.tone">
          <div class="gx-mount-cal__head"><span>Radar Alignment</span><span class="gx-tuner__badge" :data-tone="radarAlign.tone === 'good' ? 'saved' : radarAlign.tone === 'warn' ? 'review' : 'neutral'">{{ radarAlign.label }}</span></div>
          <strong>{{ radarSummary }}</strong>
          <div class="gx-mount-cal__bar" aria-hidden="true"><span :style="{ width: radarAlign.percent + '%' }"></span></div>
          <small>{{ radarAlign.detail }} · aligns radar targets with camera center</small>
        </article>
        <article class="gx-mount-cal__tile" :data-tone="cameraMount.tone">
          <div class="gx-mount-cal__head"><span>Windshield Camera Offset</span><span class="gx-tuner__badge" :data-tone="cameraMount.tone === 'good' ? 'saved' : cameraMount.tone === 'warn' ? 'review' : 'neutral'">{{ cameraMount.label }}</span></div>
          <strong>{{ cameraSummary }}</strong>
          <div class="gx-mount-cal__bar" aria-hidden="true"><span :style="{ width: cameraMount.percent + '%' }"></span></div>
          <small>{{ cameraMount.detail }} · learns from straight human driving</small>
        </article>
        <article class="gx-mount-cal__tile" :data-tone="hoodDistance.tone">
          <div class="gx-mount-cal__head"><span>Camera-to-Radar Distance</span><span class="gx-tuner__badge" :data-tone="hoodDistance.tone === 'good' ? 'saved' : hoodDistance.tone === 'warn' ? 'review' : 'neutral'">{{ hoodDistance.label }}</span></div>
          <strong>{{ hoodSummary }}</strong>
          <div class="gx-mount-cal__bar" aria-hidden="true"><span :style="{ width: hoodDistance.percent + '%' }"></span></div>
          <small>{{ hoodDistance.detail }} · stock default {{ data.radarToCamera.defaultM.toFixed(2) }} m</small>
        </article>
      </div>
      <p v-else-if="loading" class="gx-tuner__caption">Reading calibration status…</p>
    </section>
  `,
}
