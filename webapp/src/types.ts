export interface SlotScheduleRaw {
  en: boolean
  days: number
  time: string
  action?: string
}

export interface ServerScheduleRaw {
  en: boolean
  days: number
  time: string
  action?: string
  label?: string
  allStations?: boolean
  ssids?: string[]
}

export interface SlotState {
  id: number
  name: string
  ssid: string
  ssidVerified?: boolean
  manualBind?: boolean
  hasPass?: boolean
  present: boolean
  ukeyPresent?: boolean
  wifiOnline: boolean
  rssi: number
  batteryPct: number
  chargeMa: number
  chargeStage?: string
  charging: boolean
  pressing: boolean
  fault: boolean
  lastEvent: string
  restDeg: number
  pressDeg: number
  schedules?: SlotScheduleRaw[]
}

export interface KnownProfile {
  name: string
  ssid: string
  wifiPass?: string
  hasPass?: boolean
}

export interface ScheduleRule {
  id: string
  en: boolean
  time: string
  days: number
  action: string
  allStations: boolean
  ssids: string[]
  label?: string
}

export interface RackStatus {
  version: string
  time: string
  nextWake: string
  rtcOk: boolean
  ina1Ok: boolean
  ina2Ok: boolean
  mcpOk?: boolean
  busy: boolean
  busVolts: number
  maxConcurrent: number
  onInsertMin: number
  chargeCutoffPct: number
  lowBattChargePct: number
  autoDiscoverOnInsert: boolean
  ip: string
  profiles: KnownProfile[]
  schedules?: ServerScheduleRaw[]
  visibleKnown?: Array<{ ssid: string; rssi: number }>
  nearbyAps?: Array<{ ssid: string; rssi: number }>
  logs: string[]
  slots: SlotState[]
}

export interface SelfTestResult {
  pca9685: boolean
  ds3231: boolean
  oled: boolean
  ina1: boolean
  ina2: boolean
  mcp23017?: boolean
  busVolts: string | number
  summary?: string
}

export interface WakeJobResult {
  ok: boolean
  jobId: number
  status: string
  targetSsid?: string
  targetName?: string
  slotId?: number
  rssi?: number
  message?: string
  done?: boolean
  online?: boolean
}

export type MainTab = 'home' | 'mine' | 'profiles' | 'debug'
export type DebugSubTab = 'rpc' | 'cal' | 'hw' | 'log'
