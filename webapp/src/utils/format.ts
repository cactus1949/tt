import type { KnownProfile, ScheduleRule, SlotState } from '../types'

export const WEEKDAYS = ['一', '二', '三', '四', '五', '六', '日'] as const

export function formatDays(mask: number): string {
  if (mask === 0b1111111) return '每天'
  if (mask === 0b0011111) return '工作日'
  if (mask === 0b1100000) return '周末'
  const items: string[] = []
  WEEKDAYS.forEach((d, i) => {
    if ((mask >> i) & 1) items.push(`周${d}`)
  })
  return items.length ? items.join(' ') : '单次'
}

export function formatStationsScope(rule: ScheduleRule, profiles: KnownProfile[]): string {
  if (rule.allStations || !rule.ssids.length) return '全部场站'
  const names = rule.ssids.map((ssid) => {
    const p = profiles.find((x) => x.ssid === ssid)
    return p ? p.name : ssid
  })
  if (names.length <= 2) return names.join('、')
  return `${names.slice(0, 2).join('、')} 等 ${names.length} 个场站`
}

export function shortSlotName(s: SlotState): string {
  if (!s.present) return '空槽'
  const n = (s.name || '').trim()
  if (!n || /^槽\d+$/.test(n)) return '待认槽'
  return n.length > 5 ? n.slice(0, 5) : n
}

export function estStrokeMm(restDeg: number, pressDeg: number): string {
  const rad = (Math.abs(pressDeg - restDeg) * Math.PI) / 180
  return (2.8 * Math.sin(rad / 2) * 1.45).toFixed(2)
}
