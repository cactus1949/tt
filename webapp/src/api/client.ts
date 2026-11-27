import type {
  KnownProfile,
  RackStatus,
  ScheduleRule,
  SelfTestResult,
  WakeJobResult,
} from '../types'

const TOKEN_KEY = 'wifirack_token'
const HOST_KEY = 'wifirack_host'

export function getStoredToken(): string {
  return localStorage.getItem(TOKEN_KEY) || 'wifirack-1234'
}

export function setStoredToken(token: string): void {
  localStorage.setItem(TOKEN_KEY, token.trim())
}

/** 可选自定义后端地址（默认留空即同源访问：连工作台 AP 192.168.4.1 或局域网 wifirack.local 自动直连） */
export function getStoredHost(): string {
  return (localStorage.getItem(HOST_KEY) || '').replace(/\/+$/, '')
}

export function setStoredHost(host: string): void {
  localStorage.setItem(HOST_KEY, host.trim().replace(/\/+$/, ''))
}

async function request<T>(path: string, method: 'GET' | 'POST' = 'GET', body?: unknown): Promise<T> {
  const base = getStoredHost()
  const headers: Record<string, string> = {
    Authorization: 'Bearer ' + getStoredToken(),
  }
  const init: RequestInit = { method, headers }
  if (body !== undefined) {
    headers['Content-Type'] = 'application/json'
    init.body = JSON.stringify(body)
  }
  const res = await fetch(`${base}${path}`, init)
  if (!res.ok) throw new Error(`HTTP ${res.status}`)
  return (await res.json()) as T
}

export const rackApi = {
  getStatus: () => request<RackStatus>('/api/status'),
  scan: () => request<RackStatus>('/api/scan', 'POST'),
  wakeAll: () => request<RackStatus>('/api/wake-all', 'POST'),
  discover: () => request<WakeJobResult>('/api/discover', 'POST'),
  wakeBySsid: (payload: { ssid: string; name?: string; allowColdBoot?: boolean }) =>
    request<WakeJobResult>('/api/wake', 'POST', payload),
  getJob: (jobId: number) => request<WakeJobResult>(`/api/job?id=${jobId}`),
  wakeSlot: (id: number) => request<RackStatus>(`/api/slot/${id}/smart-wake`, 'POST'),
  pressSlot: (id: number, mode: 'short' | 'long') =>
    request<RackStatus>(`/api/slot/${id}/press`, 'POST', { mode }),
  chargeSlot: (id: number, on: boolean, minutes: number) =>
    request<RackStatus>(`/api/slot/${id}/charge`, 'POST', { on, minutes }),
  batterySlot: (id: number) => request<RackStatus>(`/api/slot/${id}/battery`, 'POST', {}),
  calibrateSlot: (id: number, restDeg: number, pressDeg: number, test = true) =>
    request<RackStatus>(`/api/slot/${id}/calibrate`, 'POST', { restDeg, pressDeg, test }),
  saveSlotConfig: (id: number, payload: Record<string, unknown>) =>
    request<RackStatus>(`/api/slot/${id}/config`, 'POST', payload),
  syncProfiles: (profiles: KnownProfile[]) =>
    request<{ ok: boolean; count: number }>('/api/sync-profiles', 'POST', { profiles }),
  saveSchedules: (rules: ScheduleRule[]) =>
    request<RackStatus>('/api/schedules', 'POST', {
      schedules: rules.map((r) => ({
        en: r.en,
        time: r.time,
        days: r.days,
        action: r.action || 'smart_wake',
        label: r.label || '',
        allStations: r.allStations,
        ssids: r.allStations ? [] : r.ssids,
      })),
    }),
  savePowerConfig: (payload: {
    autoDiscoverOnInsert: boolean
    maxConcurrent: number
    onInsertMin: number
    chargeCutoffPct: number
    lowBattChargePct: number
  }) => request<RackStatus>('/api/power-config', 'POST', payload),
  saveWifi: (ssid: string, pass: string) =>
    request<{ ok: boolean }>('/api/wifi', 'POST', { ssid, pass }),
  selfTest: () => request<SelfTestResult>('/api/selftest', 'POST'),
}

export function createInitialMockStatus(): RackStatus {
  const nowStr = new Date().toTimeString().slice(0, 8)
  return {
    version: '5.0',
    time: nowStr,
    nextWake: '07:55',
    rtcOk: true,
    ina1Ok: true,
    ina2Ok: true,
    mcpOk: true,
    busy: false,
    busVolts: 5.15,
    maxConcurrent: 6,
    onInsertMin: 30,
    chargeCutoffPct: 90,
    lowBattChargePct: 30,
    autoDiscoverOnInsert: true,
    ip: '192.168.4.1',
    profiles: [
      { name: '场站一', ssid: 'HUAWEI-01', hasPass: true },
      { name: '场站二', ssid: 'HUAWEI-02', hasPass: true },
      { name: '场站三', ssid: 'HUAWEI-03', hasPass: true },
      { name: '场站四', ssid: 'HUAWEI-04', hasPass: true },
    ],
    visibleKnown: [
      { ssid: 'HUAWEI-02', rssi: -38 },
      { ssid: 'HUAWEI-03', rssi: -41 },
    ],
    nearbyAps: [
      { ssid: 'HUAWEI-02', rssi: -36 },
      { ssid: 'HUAWEI-03', rssi: -41 },
      { ssid: 'HUAWEI-05', rssi: -44 },
      { ssid: 'Office-WiFi-2.4G', rssi: -62 },
      { ssid: 'Guest-2.4G', rssi: -74 },
    ],
    logs: [
      'WifiRack v5.0 就绪 · AP(WifiRack-AP 192.168.4.1) + 局域网双模访问',
      '槽 2 (场站二)、槽 3 (场站三) Wi-Fi 可搜到',
    ],
    slots: [1, 2, 3, 4, 5, 6].map((id) => ({
      id,
      name:
        id === 1
          ? '场站一'
          : id === 2
            ? '场站二'
            : id === 3
              ? '场站三'
              : id === 4
                ? '场站四'
                : '空槽',
      ssid:
        id === 1
          ? 'HUAWEI-01'
          : id === 2
            ? 'HUAWEI-02'
            : id === 3
              ? 'HUAWEI-03'
              : id === 4
                ? 'HUAWEI-04'
                : '',
      ssidVerified: id <= 4,
      manualBind: false,
      hasPass: id <= 4,
      present: id <= 4,
      ukeyPresent: id <= 4,
      wifiOnline: id === 2 || id === 3,
      rssi: id === 2 ? -38 : id === 3 ? -41 : -127,
      batteryPct: id === 2 ? 84 : id === 3 ? 76 : id === 1 ? 68 : id === 4 ? 52 : -1,
      chargeMa: id === 2 ? 860 : 0,
      chargeStage: id === 2 ? '快充' : '待机',
      charging: id === 2,
      pressing: false,
      fault: false,
      lastEvent: id === 2 || id === 3 ? 'Wi-Fi 可搜到' : id <= 4 ? '在位休眠' : '空槽',
      restDeg: 10,
      pressDeg: 106,
      schedules: [],
    })),
  }
}

export function createInitialScheduleRules(): ScheduleRule[] {
  return [
    {
      id: 'r1',
      en: true,
      time: '07:55',
      days: 0b0011111,
      action: 'smart_wake',
      allStations: true,
      ssids: [],
      label: '早间采集预唤醒',
    },
    {
      id: 'r2',
      en: false,
      time: '13:25',
      days: 0b0011111,
      action: 'smart_wake',
      allStations: false,
      ssids: ['HUAWEI-01', 'HUAWEI-02'],
      label: '午间补采唤醒',
    },
  ]
}

export function hydrateSchedulesFromStatus(status: RackStatus): ScheduleRule[] | null {
  if (Array.isArray(status.schedules) && status.schedules.length > 0) {
    return status.schedules.map((s, idx) => ({
      id: `srv_${idx}`,
      en: Boolean(s.en),
      time: s.time || '07:55',
      days: s.days ?? 0b0011111,
      action: s.action || 'smart_wake',
      label: s.label || '',
      allStations: s.allStations ?? (!s.ssids || s.ssids.length === 0),
      ssids: Array.isArray(s.ssids) ? s.ssids : [],
    }))
  }
  // 兼容旧固件仅下发 slot.schedules 的情况
  const map = new Map<string, ScheduleRule>()
  for (const slot of status.slots) {
    for (const j of slot.schedules || []) {
      const key = `${j.en ? 1 : 0}|${j.time}|${j.days}|${j.action || 'smart_wake'}`
      let existing = map.get(key)
      if (!existing) {
        existing = {
          id: `legacy_${map.size}`,
          en: Boolean(j.en),
          time: j.time || '07:55',
          days: j.days ?? 0b0011111,
          action: j.action || 'smart_wake',
          allStations: true,
          ssids: [],
        }
        map.set(key, existing)
      }
      if (slot.ssid) {
        existing.ssids.push(slot.ssid)
      }
    }
  }
  const arr = [...map.values()]
  return arr.length ? arr : null
}
