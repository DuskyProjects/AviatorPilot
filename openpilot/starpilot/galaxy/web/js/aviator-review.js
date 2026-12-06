import { GxNotice } from "./notice.js"
import { GxDialog } from "./dialog.js"
import { PlotGraph, chartGeometry } from "./plots.js"
import { requestJson } from "./startup.js"

function formatDuration(seconds) {
  if (!Number.isFinite(seconds) || seconds <= 0) return "0 min"
  if (seconds < 90) return `${Math.round(seconds)} s`
  const mins = Math.floor(seconds / 60)
  const secs = Math.round(seconds % 60)
  return secs > 0 && mins < 10 ? `${mins}m ${secs}s` : `${mins} min`
}

function formatTimestamp(ts) {
  if (!Number.isFinite(ts) || ts <= 0) return "Recorded drive"
  try {
    return new Date(ts * 1000).toLocaleString(undefined, {
      month: "short", day: "numeric", hour: "numeric", minute: "2-digit",
    })
  } catch {
    return "Recorded drive"
  }
}

function formatReason(reason, source) {
  if (source === "manual") return "Adjusted manually in Stratosphere"
  if (source === "reset") return reason === "reset_ford_baseline" ? "Reset to Ford baseline" : "Reset to AviatorPilot verified baseline"
  if (!reason) return "Automatic online curve/lane adaptation"
  return reason
    .replaceAll("_", " ")
    .replace(/ratio=([0-9.]+)/g, (_, n) => `ratio ${Number(n).toFixed(2)}`)
    .replace(/,r=([0-9.]+)/g, (_, n) => ` · ${Math.round(Number(n) * 100)}% fit`)
}

function formatSliderPreview(slider, rawVal) {
  const num = Number(rawVal)
  if (!Number.isFinite(num)) return slider.displayValue
  if (slider.isPercent) return `${Math.round(num / 0.015)}%`
  const decimals = slider.step < 0.1 ? 2 : 1
  return `${num.toFixed(decimals)}×`
}

function clampGrid(slider, value) {
  const origin = Number.isFinite(slider.gridOrigin) ? slider.gridOrigin : slider.min
  const clamped = Math.min(slider.max, Math.max(slider.min, value))
  const steps = Math.round((clamped - origin) / slider.step)
  let snapped = Number((origin + steps * slider.step).toFixed(4))
  if (snapped < slider.min - 1e-9) snapped = Number((snapped + slider.step).toFixed(4))
  if (snapped > slider.max + 1e-9) snapped = Number((snapped - slider.step).toFixed(4))
  return snapped
}

export const AviatorReviewPanel = {
  name: "AviatorReviewPanel",
  components: { GxNotice, GxDialog, PlotGraph },
  props: {
    view: { type: String, required: true },
    data: { type: Object, default: null },
    loading: { type: Boolean, default: false },
    error: { type: String, default: "" },
    unauthorized: { type: Function, required: true },
  },
  emits: ["updated", "select-view"],
  data: () => ({
    drafts: {},
    savingKey: "",
    resetting: false,
    resetConfirm: false,
    refreshing: false,
    actionError: "",
    actionNotice: "",
    showAllHistory: false,
  }),
  computed: {
    review() { return this.data?.review || null },
    scan() { return this.data?.scan || null },
    sliders() { return this.data?.sliders || [] },
    history() { return this.data?.history || [] },
    visibleHistory() { return this.showAllHistory ? this.history : this.history.slice(0, 10) },
    parked() { return this.data?.parked === true },
    scanPercent() {
      if (!this.scan?.active || !this.scan.total) return null
      return Math.min(100, Math.round((this.scan.done / this.scan.total) * 100))
    },
    heroTone() {
      if (!this.review) return "neutral"
      const h = this.review.health || {}
      if ((h.steerFaults || 0) > 0 || (h.pandaFaults || 0) > 0 || (h.lagAlerts || 0) > 0) return "review"
      return this.data?.autoLearnEnabled ? "saved" : "neutral"
    },
    vehicleName() { return this.data?.vehicleLabel || "Ford" },
    baselineLabel() { return this.data?.baselineLabel || (this.data?.isCd6 === false ? "Ford Baseline" : "CD6 Baseline") },
    baselineSummary() {
      return this.data?.baselineSummary ||
        "Low-Speed 1.00×, High-Speed 1.00×, High-Speed Straight 1.00×, Lane Change 1.00×, and Lane Centering Strength to 100%"
    },
    heroTitle() {
      if (!this.data) return "Loading Ford angle review…"
      if (this.scan?.active && !this.review) return `Scanning your latest ${this.vehicleName} drive…`
      if (!this.review) {
        return this.data.autoLearnEnabled ? "Angle Auto-Tune active" : "Angle Auto-Tune ready"
      }
      const h = this.review.health || {}
      const totalFaults = (h.steerFaults || 0) + (h.pandaFaults || 0)
      if (totalFaults > 0) return `Drive review · ${totalFaults} steering/Panda ${totalFaults === 1 ? "fault" : "faults"}`
      if (this.review.curves?.trackingPct != null) {
        return `Angle steering healthy · ${this.review.curves.trackingPct.toFixed(1)}% curve match`
      }
      return `Latest ${this.vehicleName} drive reviewed`
    },
    heroDescription() {
      if (!this.data) return "Reading Ford angle parameters and cached drive telemetry."
      const mode = this.data.controller?.mode || "Stratosphere Controller"
      const autoText = this.data.autoLearnEnabled ? "Continuous Angle Auto-Learn is on" : "Angle Auto-Learn is off"
      if (!this.review) {
        return `${mode}. ${autoText}. Complete a drive and park to analyze curve tracking and lane centering.`
      }
      const h = this.review.health || {}
      const parts = [
        `${mode}`,
        `${autoText}`,
        `${h.steerFaults ?? 0} steering faults`,
        `${h.pandaFaults ?? 0} Panda faults`,
        `${h.lagAlerts ?? 0} lag alerts`,
      ]
      if (h.liveDelayS != null) parts.push(`${h.liveDelayS.toFixed(2)}s steering lag`)
      return parts.join(" · ") + "."
    },
    curvatureChart() {
      const pts = this.review?.curvatureSeries?.points || []
      return chartGeometry(pts, ["desired", "actual"])
    },
    laneChart() {
      const pts = this.review?.laneSeries?.points || []
      return chartGeometry(pts, ["offsetCm", "zero"])
    },
    driveDeltaSummary() {
      const prev = this.review?.previousDrive
      if (!prev || !prev.routeId || prev.routeId === this.review?.routeId) return null
      const items = []
      const curPct = this.review?.curves?.trackingPct
      if (curPct != null && prev.curveTrackingPct != null) {
        const d = curPct - prev.curveTrackingPct
        items.push(`Curve tracking: ${prev.curveTrackingPct.toFixed(1)}% → ${curPct.toFixed(1)}% (${d >= 0 ? "+" : ""}${d.toFixed(1)}%)`)
      }
      const curStd = this.review?.laneCentering?.stdCm
      if (curStd != null && prev.laneStdCm != null) {
        const d = curStd - prev.laneStdCm
        items.push(`Lane spread: ±${prev.laneStdCm.toFixed(1)} → ±${curStd.toFixed(1)} cm (${d >= 0 ? "+" : ""}${d.toFixed(1)} cm)`)
      }
      const curPp = this.review?.laneCentering?.pingPongEpisodes
      if (curPp != null && prev.pingPongEpisodes != null) {
        items.push(`Ping-pong: ${prev.pingPongEpisodes} → ${curPp}`)
      }
      const curLag = this.review?.health?.lagAlerts
      if (curLag != null && prev.lagAlerts != null) {
        items.push(`Lag alerts: ${prev.lagAlerts} → ${curLag}`)
      }
      return items.length ? { routeId: prev.routeId, items } : null
    },
  },
  methods: {
    formatDuration,
    formatTimestamp,
    formatReason,
    sliderValue(slider) {
      return Object.prototype.hasOwnProperty.call(this.drafts, slider.key) ? this.drafts[slider.key] : slider.value
    },
    sliderDisplay(slider) {
      return formatSliderPreview(slider, this.sliderValue(slider))
    },
    onSliderInput(slider, event) {
      this.drafts = { ...this.drafts, [slider.key]: Number(event.target.value) }
    },
    async commitSlider(slider, rawValue) {
      if (!this.parked || this.savingKey || this.resetting) return
      const target = clampGrid(slider, Number(rawValue))
      this.savingKey = slider.key
      this.actionError = ""
      this.actionNotice = ""
      try {
        const result = await requestJson("./api/aviator/slider", {
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ key: slider.key, value: target }),
          },
        })
        const nextDrafts = { ...this.drafts }
        delete nextDrafts[slider.key]
        this.drafts = nextDrafts
        this.$emit("updated", result)
        this.actionNotice = `Saved ${slider.label} at ${result.updated?.displayValue || formatSliderPreview(slider, target)}.`
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not save slider value."
      } finally {
        this.savingKey = ""
      }
    },
    nudgeSlider(slider, direction) {
      const current = Number(this.sliderValue(slider))
      const next = clampGrid(slider, current + direction * slider.step)
      if (Math.abs(next - current) < 1e-6) return
      this.drafts = { ...this.drafts, [slider.key]: next }
      return this.commitSlider(slider, next)
    },
    async confirmReset() {
      if (!this.parked || this.resetting) return
      this.resetting = true
      this.actionError = ""
      this.actionNotice = ""
      try {
        const result = await requestJson("./api/aviator/reset", {
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ confirmed: true }),
          },
        })
        this.drafts = {}
        this.resetConfirm = false
        this.$emit("updated", result)
        this.actionNotice = `Restored ${result.baselineLabel || this.baselineLabel} (${result.baselineSummary || this.baselineSummary}).`
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not reset baseline."
      } finally {
        this.resetting = false
      }
    },
    async rescanDrive() {
      if (this.refreshing) return
      this.refreshing = true
      this.actionError = ""
      this.actionNotice = ""
      try {
        const result = await requestJson("./api/aviator/refresh", {
          request: {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({}),
          },
        })
        this.$emit("updated", result)
        this.actionNotice = `Started re-scanning your latest ${this.vehicleName} drive in the background.`
      } catch (err) {
        if (err.status === 401) this.unauthorized()
        else this.actionError = err.message || "Could not start drive scan."
      } finally {
        this.refreshing = false
      }
    },
  },
  template: `<div class="gx-aviator">
    <GxDialog v-if="resetConfirm" labelledby="aviator-reset-title" @close="!resetting && (resetConfirm = false)">
      <h3 id="aviator-reset-title">Reset to {{ baselineLabel }}?</h3>
      <p>This sets {{ baselineSummary }}.</p>
      <div class="gx-dialog__actions">
        <button type="button" class="gx-btn gx-btn--tonal" :disabled="resetting" @click="resetConfirm = false">Cancel</button>
        <button type="button" class="gx-btn" :disabled="resetting || !parked" @click="confirmReset">{{ resetting ? 'Resetting…' : 'Reset baseline' }}</button>
      </div>
    </GxDialog>
    <GxNotice v-if="error" tone="danger">{{ error }}</GxNotice>
    <GxNotice v-if="actionError" tone="danger">{{ actionError }}</GxNotice>
    <GxNotice v-if="actionNotice" tone="success">{{ actionNotice }}</GxNotice>
    <section v-if="scan?.active" class="gx-card gx-tuner__analysis" aria-label="Drive scan progress">
      <div>
        <h3>Scanning latest {{ vehicleName }} drive…</h3>
        <p>Route {{ scan.routeId }} · {{ scan.done }} / {{ scan.total }} segments analyzed</p>
      </div>
      <div class="gx-tuner__analysis-track" :class="{ 'is-indeterminate': scanPercent === null }" role="progressbar" :aria-valuenow="scanPercent ?? undefined" aria-valuemin="0" aria-valuemax="100">
        <span :style="scanPercent === null ? {} : { width: scanPercent + '%' }"></span>
      </div>
    </section>

    <template v-if="view === 'overview'">
      <section class="gx-card gx-tuner__drive" :data-tone="heroTone" aria-label="Ford Angle Auto-Tune overview">
        <div class="gx-tuner__drive-mark" aria-hidden="true">
          <i class="bi" :class="heroTone === 'saved' ? 'bi-check2-circle' : heroTone === 'review' ? 'bi-exclamation-triangle' : 'bi-speedometer2'"></i>
        </div>
        <div class="gx-tuner__drive-copy">
          <p class="gx-tuner__eyebrow">AVIATORPILOT ANGLE AUTO-TUNE</p>
          <h3>{{ heroTitle }}</h3>
          <p>{{ heroDescription }}</p>
          <p class="gx-tuner__summary">
            <template v-if="review">Drive {{ review.routeId }} · {{ review.segmentsScanned }}/{{ review.segmentsTotal }} segments · {{ history.length }} {{ history.length === 1 ? 'adaptation' : 'adaptations' }} logged</template>
            <template v-else-if="data">{{ data.vehicleLabel }} · Waiting for a closed drive recording</template>
            <template v-else>Connecting to Ford angle telemetry…</template>
          </p>
          <div v-if="driveDeltaSummary" class="gx-tuner__area-tags" aria-label="Comparison to previous drive">
            <span>vs. {{ driveDeltaSummary.routeId }}</span>
            <span v-for="(line, idx) in driveDeltaSummary.items" :key="idx">{{ line }}</span>
          </div>
        </div>
        <div class="gx-tuner__drive-actions">
          <button type="button" class="gx-btn gx-btn--tonal" @click="$emit('select-view', 'tune')">Tune sliders<i class="bi bi-arrow-right" aria-hidden="true"></i></button>
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="refreshing || scan?.active" @click="rescanDrive">
            <i class="bi bi-arrow-clockwise" aria-hidden="true"></i>{{ scan?.active ? 'Scanning…' : 'Re-scan drive' }}
          </button>
        </div>
      </section>

      <div v-if="review" class="gx-aviator__metrics">
        <article class="gx-card gx-aviator__stat" :data-tone="(review.health.steerFaults || 0) + (review.health.pandaFaults || 0) === 0 ? 'good' : 'warn'">
          <span class="gx-tuner__eyebrow">SAFETY &amp; FAULTS</span>
          <strong>{{ review.health.steerFaults }} / {{ review.health.pandaFaults }}</strong>
          <small>Steer / Panda faults · {{ review.health.lagAlerts }} lag alerts</small>
        </article>
        <article class="gx-card gx-aviator__stat" :data-tone="review.curves.verdict === 'On target' ? 'good' : 'neutral'">
          <span class="gx-tuner__eyebrow">CURVE TRACKING</span>
          <strong>{{ review.curves.trackingPct != null ? review.curves.trackingPct.toFixed(1) + '%' : '—' }}</strong>
          <small>{{ review.curves.verdict }}<template v-if="review.curves.rmseMrad != null"> · {{ review.curves.rmseMrad.toFixed(2) }} /km RMS</template><template v-if="review.curves.correlationPct != null"> · {{ review.curves.correlationPct.toFixed(0) }}% fit</template><template v-if="review.curves.residualLagMs != null"> · {{ review.curves.residualLagMs >= 0 ? '+' : '' }}{{ review.curves.residualLagMs }}ms lag</template></small>
        </article>
        <article class="gx-card gx-aviator__stat" :data-tone="(review.laneCentering.pingPongEpisodes || 0) === 0 ? 'good' : 'warn'">
          <span class="gx-tuner__eyebrow">LANE CENTERING</span>
          <strong>{{ review.laneCentering.biasCm != null ? (review.laneCentering.biasCm >= 0 ? '+' : '') + review.laneCentering.biasCm.toFixed(1) + ' cm' : '—' }}</strong>
          <small><template v-if="review.laneCentering.stdCm != null">±{{ review.laneCentering.stdCm.toFixed(1) }} cm spread · </template>{{ review.laneCentering.pingPongEpisodes }} ping-pong</small>
        </article>
        <article class="gx-card gx-aviator__stat">
          <span class="gx-tuner__eyebrow">DRIVE SUMMARY</span>
          <strong>{{ formatDuration(review.durationS) }}</strong>
          <small>{{ formatDuration(review.latActiveS) }} active · {{ review.maxSpeedMph.toFixed(0) }} mph max<template v-if="review.health.liveDelayS != null"> · {{ review.health.liveDelayS.toFixed(2) }}s lag</template></small>
        </article>
      </div>

      <div class="gx-tuner__overview-grid">
        <section class="gx-card gx-tuner__section gx-tuner__response">
          <div class="gx-tuner__section-heading">
            <div>
              <p class="gx-tuner__eyebrow">ANGLE CURVATURE RESPONSE</p>
              <h3>Desired vs. actual curvature</h3>
            </div>
            <span class="gx-tuner__pill">{{ review?.curvatureSeries ? 'Seg #' + review.curvatureSeries.segment + ' · ' + review.curvatureSeries.durationS.toFixed(0) + 's' : 'Waiting for drive' }}</span>
          </div>
          <p class="gx-tuner__graph-explainer">Peak curved window from your latest drive, delay-aligned using measured steering lag.</p>
          <template v-if="review?.curvatureSeries && curvatureChart.valid">
            <PlotGraph :chart="curvatureChart" title="Delay-aligned desired and measured curvature in 1/km" start-label="Start · 0s" :end-label="'End · ' + review.curvatureSeries.durationS.toFixed(0) + 's'" />
            <div class="gx-tuner__legend">
              <span class="gx-tuner__requested">Desired curvature</span>
              <span class="gx-tuner__measured">Actual curvature</span>
              <small>1/km · delay aligned</small>
            </div>
          </template>
          <div v-else class="gx-tuner__empty">
            <i class="bi bi-activity" aria-hidden="true"></i>
            <h4>No curved window recorded yet</h4>
            <p>Once a closed {{ vehicleName }} drive with active steering above 21 mph is scanned, your curve tracking plot appears here.</p>
          </div>
        </section>

        <section class="gx-card gx-tuner__section gx-tuner__response">
          <div class="gx-tuner__section-heading">
            <div>
              <p class="gx-tuner__eyebrow">LANE POSITIONING</p>
              <h3>Lane center offset</h3>
            </div>
            <span class="gx-tuner__pill">{{ review?.laneSeries ? 'Seg #' + review.laneSeries.segment + ' · ' + review.laneSeries.durationS.toFixed(0) + 's' : 'Waiting for drive' }}</span>
          </div>
          <p class="gx-tuner__graph-explainer">Clean straightaway lane offset in centimeters. Tight around 0 cm with no alternating swings is ideal.</p>
          <template v-if="review?.laneSeries && laneChart.valid">
            <PlotGraph :chart="laneChart" title="Lane center offset in centimeters" start-label="Start · 0s" :end-label="'End · ' + review.laneSeries.durationS.toFixed(0) + 's'" />
            <div class="gx-tuner__legend">
              <span class="gx-tuner__requested">Lane offset (cm)</span>
              <span class="gx-tuner__measured">Center line (0 cm)</span>
              <small>cm · &gt;30 mph straights</small>
            </div>
          </template>
          <div v-else class="gx-tuner__empty">
            <i class="bi bi-signpost-split" aria-hidden="true"></i>
            <h4>No straightaway lane window yet</h4>
            <p>Needs active lane keeping above 30 mph with both lane lines visible.</p>
          </div>
        </section>
      </div>
    </template>

    <template v-else-if="view === 'tune'">
      <section class="gx-card gx-tuner__saved-list" aria-labelledby="aviator-status-title">
        <div class="gx-tuner__section-heading">
          <div>
            <h3 id="aviator-status-title">{{ vehicleName }} angle setup</h3>
            <p>{{ data?.controller?.mode || 'Stratosphere Controller' }} · {{ data?.autoLearnEnabled ? 'Online Angle Auto-Learn active' : 'Online Angle Auto-Learn paused' }}</p>
          </div>
          <span class="gx-tuner__badge" :data-tone="data?.autoLearnEnabled ? 'saved' : 'neutral'">{{ data?.autoLearnEnabled ? 'Auto-Learn On' : 'Auto-Learn Off' }}</span>
        </div>
        <div class="gx-tuner__area-tags" v-if="data?.controller">
          <span>SteerAngle Curvature: {{ data.controller.steerAngleCurvature ? 'On' : 'Off' }}</span>
          <span>Lane Centering: {{ data.controller.laneCentering ? 'On' : 'Off' }} ({{ data.controller.laneCenterOffsetCm >= 0 ? '+' : '' }}{{ data.controller.laneCenterOffsetCm.toFixed(0) }} cm)</span>
          <span>Always-On Lateral: {{ data.controller.alwaysOnLateral ? 'On' : 'Off' }}</span>
          <span>OP Long: {{ data.controller.opLong ? 'On' : 'Off' }}</span>
          <span v-for="feat in (data.controller.nextGenFeatures || [])" :key="feat">{{ feat }}</span>
        </div>
        <div class="gx-aviator__reset-row">
          <p class="gx-tuner__caption">Manual edits pause Auto-Learn on that parameter for 60 s so your choice always sticks.</p>
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="!parked || resetting || data?.allAtBaseline" @click="resetConfirm = true">
            <i class="bi bi-arrow-counterclockwise" aria-hidden="true"></i>Reset to {{ baselineLabel }}
          </button>
        </div>
      </section>

      <GxNotice v-if="data && !parked">Sliders are locked while driving. Park to edit your {{ vehicleName }} tune.</GxNotice>

      <section class="gx-card gx-tuner__section" aria-label="Ford angle tuning sliders">
        <div class="gx-tuner__section-heading">
          <div>
            <p class="gx-tuner__eyebrow">LIVE ANGLE &amp; LANE SLIDERS</p>
            <h3>Auto-tuned parameters</h3>
            <p>All five sliders stay synced with Galaxy Settings and the online Angle Auto-Tuner.</p>
          </div>
        </div>
        <div class="gx-aviator__sliders">
          <article v-for="slider in sliders" :key="slider.key" class="gx-aviator__slider">
            <div class="gx-aviator__slider-head">
              <div>
                <h4>{{ slider.label }}</h4>
                <p>{{ slider.description }}</p>
              </div>
              <div class="gx-aviator__slider-val">
                <strong>{{ sliderDisplay(slider) }}</strong>
                <span class="gx-tuner__badge" :data-tone="slider.atBaseline ? 'saved' : 'review'">
                  {{ slider.atBaseline ? 'At baseline' : 'Baseline ' + slider.baselineLabel }}
                </span>
              </div>
            </div>
            <div class="gx-aviator__slider-controls">
              <button type="button" class="gx-btn gx-btn--tonal gx-aviator__step-btn" :disabled="!parked || savingKey === slider.key || resetting" :aria-label="'Decrease ' + slider.label" @click="nudgeSlider(slider, -1)">−</button>
              <input
                type="range"
                :min="slider.min"
                :max="slider.max"
                :step="slider.step"
                :value="sliderValue(slider)"
                :disabled="!parked || savingKey === slider.key || resetting"
                :aria-label="slider.label"
                @input="onSliderInput(slider, $event)"
                @change="commitSlider(slider, $event.target.value)"
              />
              <button type="button" class="gx-btn gx-btn--tonal gx-aviator__step-btn" :disabled="!parked || savingKey === slider.key || resetting" :aria-label="'Increase ' + slider.label" @click="nudgeSlider(slider, 1)">+</button>
            </div>
            <div class="gx-aviator__slider-meta">
              <span>Range {{ slider.isPercent ? Math.round(slider.min / 0.015) + '% – ' + Math.round(slider.max / 0.015) + '%' : slider.min.toFixed(2) + '× – ' + slider.max.toFixed(2) + '×' }}</span>
              <span>Auto-Learn bounds {{ slider.isPercent ? Math.round(slider.autoMin / 0.015) + '% – ' + Math.round(slider.autoMax / 0.015) + '%' : slider.autoMin.toFixed(2) + '× – ' + slider.autoMax.toFixed(2) + '×' }}</span>
            </div>
          </article>
        </div>
      </section>
    </template>

    <template v-else-if="view === 'activity'">
      <section v-if="review?.curves?.buckets?.length" class="gx-card gx-tuner__section" aria-label="Curve tracking breakdown">
        <div class="gx-tuner__section-heading">
          <div>
            <p class="gx-tuner__eyebrow">CURVE TRACKING BREAKDOWN</p>
            <h3>By corner sharpness</h3>
          </div>
          <span class="gx-tuner__pill">Drive {{ review.routeId }}</span>
        </div>
        <p class="gx-tuner__graph-explainer">Hands-free tracking within Ford LKAS steering limits (≤ {{ (review.curves.lkasMaxCurvMrad ?? 10).toFixed(0) }} /km · ≤ {{ (review.curves.lkasMaxLatAccelMps2 ?? 2).toFixed(1) }} m/s²). Driver takeovers and turns beyond EPS authority are excluded.</p>
        <div class="gx-aviator__buckets">
          <article v-for="bucket in review.curves.buckets" :key="bucket.id" class="gx-aviator__bucket">
            <div class="gx-aviator__bucket-head">
              <h4>{{ bucket.label }}</h4>
              <span class="gx-tuner__badge" :data-tone="bucket.verdict === 'On target' ? 'saved' : ['Few samples', 'At LKAS limit', 'Driver takeover'].includes(bucket.verdict) ? 'neutral' : 'review'">{{ bucket.verdict }}</span>
            </div>
            <strong>{{ bucket.trackingPct != null ? bucket.trackingPct.toFixed(1) + '%' : '—' }}</strong>
            <small>{{ bucket.range }} · {{ bucket.samples.toLocaleString() }} pts<template v-if="bucket.rmseMrad != null"> · {{ bucket.rmseMrad.toFixed(2) }} /km RMS</template><template v-if="bucket.correlationPct != null"> · {{ bucket.correlationPct.toFixed(0) }}% fit</template><template v-if="(bucket.lkasLimitedSamples || 0) > 0"> · {{ bucket.lkasLimitedSamples.toLocaleString() }} beyond LKAS cap</template><template v-else-if="bucket.samples < 15 && (bucket.takeoverSamples || 0) >= 15"> · {{ bucket.takeoverSamples.toLocaleString() }} takeover pts</template></small>
          </article>
        </div>
      </section>

      <section v-if="review?.regimes" class="gx-card gx-tuner__section" aria-label="Auto-Tune learning regimes">
        <div class="gx-tuner__section-heading">
          <div>
            <p class="gx-tuner__eyebrow">AUTO-TUNE LEARNING SIGNALS</p>
            <h3>Per-regime plant telemetry</h3>
          </div>
          <span v-if="review.curves?.residualLagMs != null" class="gx-tuner__pill">Lag err {{ review.curves.residualLagMs >= 0 ? '+' : '' }}{{ review.curves.residualLagMs }} ms</span>
        </div>
        <p class="gx-tuner__graph-explainer">Clean hands-free data feeding each Auto-Tune slider. Mild 5–12% deviations require two agreeing windows and ≥ 80% curve fit (≥ 65% crown-free straight fit) before stepping.</p>
        <div class="gx-aviator__buckets">
          <article v-for="regime in [review.regimes.cityCurve, review.regimes.hwyCurve, review.regimes.hwyStraight].filter(Boolean)" :key="regime.id" class="gx-aviator__bucket">
            <div class="gx-aviator__bucket-head">
              <h4>{{ regime.label }}</h4>
              <span class="gx-tuner__badge" :data-tone="regime.verdict === 'On target' ? 'saved' : ['Few samples', 'At LKAS limit', 'Driver takeover'].includes(regime.verdict) ? 'neutral' : 'review'">{{ regime.verdict }}</span>
            </div>
            <strong>{{ regime.trackingPct != null ? regime.trackingPct.toFixed(1) + '%' : '—' }}</strong>
            <small><template v-if="regime.targetParam">{{ regime.targetParam }} · </template>{{ regime.range }}<template v-if="regime.durationS != null"> · {{ regime.durationS.toFixed(0) }}s clean</template><template v-if="regime.correlationPct != null"> · {{ regime.correlationPct.toFixed(0) }}% fit</template></small>
          </article>
        </div>
      </section>

      <section class="gx-card gx-tuner__section" aria-label="Aviator Auto-Tune activity">
        <div class="gx-tuner__section-heading">
          <div>
            <p class="gx-tuner__eyebrow">ANGLE AUTO-TUNE ACTIVITY</p>
            <h3>Adaptation timeline</h3>
          </div>
          <button type="button" class="gx-btn gx-btn--tonal" :disabled="refreshing || scan?.active" @click="rescanDrive">
            <i class="bi bi-arrow-clockwise" aria-hidden="true"></i>{{ scan?.active ? 'Scanning…' : 'Re-scan Latest Drive' }}
          </button>
        </div>
        <ol v-if="visibleHistory.length" class="gx-tuner__timeline">
          <li v-for="(item, index) in visibleHistory" :key="index">
            <span class="gx-tuner__timeline-dot" :class="{ 'gx-tuner__timeline-dot--applied': item.source === 'auto' }"></span>
            <div>
              <strong>{{ item.label }} · {{ item.oldText }} → {{ item.newText }}</strong>
              <p>{{ formatReason(item.reason, item.source) }}</p>
              <small>{{ formatTimestamp(item.ts) }} · {{ item.source === 'auto' ? 'Auto-Tuned' : item.source === 'reset' ? 'Baseline Reset' : 'Manual Edit' }}<template v-if="item.routeId"> · Drive {{ item.routeId }}</template></small>
            </div>
          </li>
        </ol>
        <div v-else class="gx-tuner__empty">
          <i class="bi bi-clock-history" aria-hidden="true"></i>
          <h4>No adaptations recorded yet</h4>
          <p>When Angle Auto-Tune refines curve factors or dials back lane ping-pong during a drive, each adjustment is logged here.</p>
        </div>
        <button v-if="history.length > 10" type="button" class="gx-btn gx-btn--tonal" @click="showAllHistory = !showAllHistory">
          {{ showAllHistory ? 'Show recent activity' : 'Show all ' + history.length + ' adaptations' }}
        </button>
      </section>
    </template>
  </div>`,
}
