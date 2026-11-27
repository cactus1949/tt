import { useEffect, useState } from 'react'
import { Sheet, Toggle } from 'konsta/react'
import { Power, Radar, Wifi, X, Zap } from 'lucide-react'
import type { KnownProfile, RackStatus, ScheduleRule } from '../types'
import { WEEKDAYS } from '../utils/format'
import { getStoredHost, getStoredToken } from '../api/client'

export type ActiveSheet =
  | null
  | { type: 'slot'; id: number }
  | { type: 'sched'; index: number }
  | { type: 'profile'; index: number }
  | { type: 'power' }
  | { type: 'net' }

interface Props {
  sheet: ActiveSheet
  status: RackStatus
  ukeyPresent: boolean[]
  schedules: ScheduleRule[]
  scanning?: boolean
  onScanNearby?: () => void
  onClose: () => void
  onWakeSlot: (id: number) => void
  onChargeSlot: (id: number) => void
  onBatterySlot: (id: number) => void
  onSaveSchedule: (index: number, rule: ScheduleRule) => void
  onDeleteSchedule: (index: number) => void
  onSaveProfile: (index: number, profile: KnownProfile) => void
  onDeleteProfile: (index: number) => void
  onSavePower: (payload: {
    autoDiscoverOnInsert: boolean
    maxConcurrent: number
    onInsertMin: number
    chargeCutoffPct: number
    lowBattChargePct: number
  }) => void
  onSaveWifi: (ssid: string, pass: string) => void
  onSaveConnection: (host: string, token: string) => void
}

export default function AppSheets({
  sheet,
  status,
  ukeyPresent,
  schedules,
  scanning,
  onScanNearby,
  onClose,
  onWakeSlot,
  onChargeSlot,
  onBatterySlot,
  onSaveSchedule,
  onDeleteSchedule,
  onSaveProfile,
  onDeleteProfile,
  onSavePower,
  onSaveWifi,
  onSaveConnection,
}: Props) {
  // 定时草稿（按场站 SSID 选择，与槽位完全解耦）
  const [schedDraft, setSchedDraft] = useState<ScheduleRule>({
    id: '',
    en: true,
    time: '08:00',
    days: 0b0011111,
    action: 'smart_wake',
    allStations: true,
    ssids: [],
    label: '',
  })

  // 档案草稿
  const [pfName, setPfName] = useState('')
  const [pfSsid, setPfSsid] = useState('')
  const [pfPass, setPfPass] = useState('')
  const [pfHasPass, setPfHasPass] = useState(false)

  // 电源草稿
  const [autoDisc, setAutoDisc] = useState(true)
  const [maxChg, setMaxChg] = useState(6)
  const [insMin, setInsMin] = useState(30)
  const [cutoffPct, setCutoffPct] = useState(90)
  const [lowPct, setLowPct] = useState(30)

  // 配网与连接草稿
  const [wifiSsid, setWifiSsid] = useState('')
  const [wifiPass, setWifiPass] = useState('')
  const [hostUrl, setHostUrl] = useState('')
  const [tokenVal, setTokenVal] = useState('')

  // 周边 2.4G Wi-Fi 扫描下拉开关
  const [showPfScan, setShowPfScan] = useState(false)
  const [showNetScan, setShowNetScan] = useState(false)

  // 删除二次确认弹窗状态
  const [confirmDelete, setConfirmDelete] = useState<
    null | { kind: 'profile' | 'sched'; index: number; title: string; message: string }
  >(null)

  useEffect(() => {
    setConfirmDelete(null)
    setShowPfScan(false)
    setShowNetScan(false)
    if (!sheet) return
    if (sheet.type === 'sched') {
      if (sheet.index >= 0 && schedules[sheet.index]) {
        const cur = schedules[sheet.index]
        setSchedDraft({
          ...cur,
          allStations: cur.allStations ?? !cur.ssids.length,
          ssids: [...(cur.ssids || [])],
        })
      } else {
        setSchedDraft({
          id: `r_${Date.now()}`,
          en: true,
          time: '08:00',
          days: 0b0011111,
          action: 'smart_wake',
          allStations: true,
          ssids: [],
          label: '',
        })
      }
    } else if (sheet.type === 'profile') {
      const existing = sheet.index >= 0 ? status.profiles[sheet.index] : null
      setPfName(existing?.name || '')
      setPfSsid(existing?.ssid || '')
      setPfPass('')
      setPfHasPass(Boolean(existing?.hasPass))
    } else if (sheet.type === 'power') {
      setAutoDisc(Boolean(status.autoDiscoverOnInsert))
      setMaxChg(status.maxConcurrent)
      setInsMin(status.onInsertMin)
      setCutoffPct(status.chargeCutoffPct ?? 90)
      setLowPct(status.lowBattChargePct ?? 30)
    } else if (sheet.type === 'net') {
      setWifiSsid('')
      setWifiPass('')
      setHostUrl(getStoredHost())
      setTokenVal(getStoredToken())
    }
  }, [sheet])

  const slot = sheet?.type === 'slot' ? status.slots[sheet.id - 1] : null

  return (
    <>
    <Sheet
      opened={Boolean(sheet)}
      onBackdropClick={onClose}
      className={`!left-1/2 !w-full !max-w-[430px] !-translate-x-1/2 !rounded-t-[26px] !bg-white pb-safe ${
        sheet ? '' : 'pointer-events-none !invisible'
      }`}
    >
      <div className="max-h-[82svh] overflow-y-auto px-4 pt-2.5 pb-6">
        <div className="mx-auto mb-3.5 h-1 w-10 rounded-full bg-slate-300" />

        {/* 1. 单槽详情与控制抽屉 */}
        {sheet?.type === 'slot' && slot && (
          <div>
            <div className="mb-3.5 flex items-start justify-between gap-2">
              <div>
                <div className="flex flex-wrap items-center gap-2 text-[17px] font-bold text-slate-900">
                  <span>
                    槽 {slot.id} · {slot.present ? slot.name : '空槽'}
                  </span>
                  <span
                    className={`rounded-full px-2 py-0.5 text-[11px] font-semibold ${
                      !slot.present
                        ? 'bg-slate-100 text-slate-500'
                        : slot.pressing
                          ? 'bg-sky-50 text-sky-600'
                          : slot.wifiOnline
                            ? 'bg-emerald-50 text-emerald-700'
                            : 'bg-amber-50 text-amber-700'
                    }`}
                  >
                    {!slot.present
                      ? '空槽'
                      : slot.pressing
                        ? '唤醒中'
                        : slot.wifiOnline
                          ? 'Wi-Fi 可搜到'
                          : 'Wi-Fi 搜不到'}
                  </span>
                </div>
                <div className="mt-0.5 text-[12px] text-slate-500">
                  UKey {ukeyPresent[slot.id - 1] ? '已插入' : '未插入'}
                  {slot.present && slot.lastEvent ? ` · ${slot.lastEvent}` : ''}
                </div>
              </div>
              <button
                type="button"
                onClick={onClose}
                className="flex h-8 w-8 shrink-0 items-center justify-center rounded-full bg-slate-100 text-slate-500"
              >
                <X className="h-4 w-4" />
              </button>
            </div>

            <div className="mb-3.5 grid grid-cols-3 gap-2">
              <div className="rounded-2xl border border-slate-900/6 bg-slate-50 p-2.5 text-center">
                <div className="text-[11px] text-slate-500">Wi-Fi 信号</div>
                <div className="num mt-0.5 text-[13.5px] font-bold text-slate-900">
                  {slot.present && slot.wifiOnline ? `${slot.rssi} dBm` : '未搜到'}
                </div>
              </div>
              <div className="rounded-2xl border border-slate-900/6 bg-slate-50 p-2.5 text-center">
                <div className="text-[11px] text-slate-500">电池电量</div>
                <div className="num mt-0.5 text-[13.5px] font-bold text-slate-900">
                  {slot.present && slot.batteryPct >= 0 ? `${slot.batteryPct}%` : '--'}
                </div>
              </div>
              <div className="rounded-2xl border border-slate-900/6 bg-slate-50 p-2.5 text-center">
                <div className="text-[11px] text-slate-500">充电电流</div>
                <div className="num mt-0.5 text-[13.5px] font-bold text-slate-900">
                  {slot.present && slot.charging ? `${slot.chargeMa} mA` : '待机'}
                </div>
              </div>
            </div>

            <div className="space-y-2.5">
              <button
                type="button"
                disabled={!slot.present}
                onClick={() => onWakeSlot(slot.id)}
                className="inline-flex h-11.5 w-full items-center justify-center gap-2 rounded-2xl bg-[#182026] text-[14px] font-bold text-white disabled:opacity-40 active:scale-[0.98] transition-transform"
              >
                <Power className="h-4 w-4" />
                <span>{slot.wifiOnline ? '已可搜到 Wi-Fi（安全跳过）' : '立即唤醒并确认可搜到'}</span>
              </button>
              <div className="grid grid-cols-2 gap-2.5">
                <button
                  type="button"
                  disabled={!slot.present}
                  onClick={() => onChargeSlot(slot.id)}
                  className={`inline-flex h-11 items-center justify-center gap-1.5 rounded-2xl text-[13.5px] font-bold disabled:opacity-40 ${
                    slot.charging
                      ? 'bg-amber-50 text-amber-700'
                      : 'bg-emerald-50 text-emerald-700'
                  }`}
                >
                  <Zap className="h-4 w-4" />
                  <span>{slot.charging ? '停止充电' : '开启充电'}</span>
                </button>
                <button
                  type="button"
                  disabled={!slot.present}
                  onClick={() => onBatterySlot(slot.id)}
                  className="inline-flex h-11 items-center justify-center rounded-2xl border border-slate-900/12 bg-white text-[13.5px] font-bold text-slate-800 disabled:opacity-40"
                >
                  读取电量
                </button>
              </div>
            </div>
          </div>
        )}

        {/* 2. 新建 / 编辑定时任务抽屉 */}
        {sheet?.type === 'sched' && (
          <div>
            <div className="mb-3 flex items-center justify-between">
              <div className="text-[17px] font-bold text-slate-900">
                {sheet.index < 0 ? '新建定时唤醒' : '编辑定时唤醒'}
              </div>
              <button
                type="button"
                onClick={onClose}
                className="flex h-8 w-8 items-center justify-center rounded-full bg-slate-100 text-slate-500"
              >
                <X className="h-4 w-4" />
              </button>
            </div>

            <label className="mb-1 block text-[12px] font-semibold text-slate-500">触发时间</label>
            <input
              type="time"
              value={schedDraft.time}
              onChange={(e) => setSchedDraft((d) => ({ ...d, time: e.target.value || d.time }))}
              className="num h-13 w-full rounded-2xl border border-slate-900/12 bg-slate-50 text-center text-[26px] font-bold text-slate-900 outline-none focus:border-[#0f6cbd] focus:bg-white"
            />

            <label className="mt-3 mb-1 block text-[12px] font-semibold text-slate-500">
              备注名称（选填）
            </label>
            <input
              type="text"
              value={schedDraft.label || ''}
              onChange={(e) => setSchedDraft((d) => ({ ...d, label: e.target.value }))}
              placeholder="例如：早间采集预唤醒"
              className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px] outline-none focus:border-[#0f6cbd] focus:bg-white"
            />

            <div className="mt-3.5 mb-1.5 flex items-center justify-between">
              <span className="text-[12px] font-semibold text-slate-500">重复周期</span>
              <div className="flex gap-1.5">
                <button
                  type="button"
                  onClick={() => setSchedDraft((d) => ({ ...d, days: 0b0011111 }))}
                  className="rounded-full border border-slate-900/12 bg-slate-50 px-2.5 py-0.5 text-[11px] font-semibold text-slate-600"
                >
                  工作日
                </button>
                <button
                  type="button"
                  onClick={() => setSchedDraft((d) => ({ ...d, days: 0b1111111 }))}
                  className="rounded-full border border-slate-900/12 bg-slate-50 px-2.5 py-0.5 text-[11px] font-semibold text-slate-600"
                >
                  每天
                </button>
              </div>
            </div>
            <div className="grid grid-cols-7 gap-1.5">
              {WEEKDAYS.map((d, i) => {
                const on = Boolean((schedDraft.days >> i) & 1)
                return (
                  <button
                    key={d}
                    type="button"
                    onClick={() => setSchedDraft((prev) => ({ ...prev, days: prev.days ^ (1 << i) }))}
                    className={`h-9.5 rounded-full text-[13px] font-bold transition-colors ${
                      on
                        ? 'bg-[#182026] text-white'
                        : 'border border-slate-900/12 bg-slate-50 text-slate-500'
                    }`}
                  >
                    {d}
                  </button>
                )
              })}
            </div>

            <div className="mt-3.5 mb-1.5 flex items-center justify-between">
              <span className="text-[12px] font-semibold text-slate-500">目标场站（随身 Wi-Fi 可任意插槽）</span>
              <button
                type="button"
                onClick={() => setSchedDraft((d) => ({ ...d, allStations: true, ssids: [] }))}
                className={`rounded-full px-2.5 py-0.5 text-[11px] font-semibold transition-colors ${
                  schedDraft.allStations
                    ? 'bg-[#0f6cbd] text-white'
                    : 'border border-slate-900/12 bg-slate-50 text-slate-600'
                }`}
              >
                全部场站
              </button>
            </div>
            {status.profiles.length > 0 ? (
              <div className="flex flex-wrap gap-1.5">
                {status.profiles.map((p) => {
                  const selected = !schedDraft.allStations && schedDraft.ssids.includes(p.ssid)
                  return (
                    <button
                      key={p.ssid}
                      type="button"
                      onClick={() =>
                        setSchedDraft((prev) => {
                          if (prev.allStations) {
                            return { ...prev, allStations: false, ssids: [p.ssid] }
                          }
                          const exists = prev.ssids.includes(p.ssid)
                          const next = exists
                            ? prev.ssids.filter((x) => x !== p.ssid)
                            : [...prev.ssids, p.ssid]
                          if (!next.length || next.length === status.profiles.length) {
                            return { ...prev, allStations: true, ssids: [] }
                          }
                          return { ...prev, allStations: false, ssids: next }
                        })
                      }
                      className={`h-9 rounded-xl px-3 text-[12.5px] font-bold transition-colors ${
                        selected
                          ? 'bg-[#0f6cbd] text-white shadow-xs'
                          : schedDraft.allStations
                            ? 'border border-[#0f6cbd]/25 bg-[#e6f2fc]/70 text-[#0b4f8a]'
                            : 'border border-slate-900/12 bg-slate-50 text-slate-500'
                      }`}
                    >
                      {p.name}
                    </button>
                  )
                })}
              </div>
            ) : (
              <div className="rounded-xl border border-dashed border-slate-900/12 bg-slate-50 px-3 py-2.5 text-[12px] text-slate-500">
                尚未配置设备档案，当前将默认唤醒全部在位设备（可在「我的 → 设备档案」中初始化）。
              </div>
            )}

            <div className="mt-4 space-y-2">
              <button
                type="button"
                onClick={() => {
                  onSaveSchedule(sheet.index, schedDraft)
                  onClose()
                }}
                className="h-11.5 w-full rounded-2xl bg-[#182026] text-[14px] font-bold text-white active:scale-[0.98]"
              >
                保存定时计划
              </button>
              {sheet.index >= 0 && (
                <button
                  type="button"
                  onClick={() =>
                    setConfirmDelete({
                      kind: 'sched',
                      index: sheet.index,
                      title: '确认删除定时？',
                      message: `将删除 ${schedDraft.time} 的定时唤醒计划。`,
                    })
                  }
                  className="h-11 w-full rounded-2xl bg-red-50 text-[13.5px] font-bold text-red-600"
                >
                  删除此定时
                </button>
              )}
            </div>
          </div>
        )}

        {/* 3. 新增 / 编辑设备档案抽屉（增删改查） */}
        {sheet?.type === 'profile' && (
          <div>
            <div className="mb-3 flex items-center justify-between">
              <div className="text-[17px] font-bold text-slate-900">
                {sheet.index < 0 ? '新增设备档案' : '编辑设备档案'}
              </div>
              <button
                type="button"
                onClick={onClose}
                className="flex h-8 w-8 items-center justify-center rounded-full bg-slate-100 text-slate-500"
              >
                <X className="h-4 w-4" />
              </button>
            </div>

            <label className="mb-1 block text-[12px] font-semibold text-slate-500">场站名称</label>
            <input
              type="text"
              value={pfName}
              onChange={(e) => setPfName(e.target.value)}
              placeholder="例如：场站一"
              className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px] outline-none focus:border-[#0f6cbd] focus:bg-white"
            />

            <div className="mt-3 mb-1 flex items-center justify-between">
              <label className="text-[12px] font-semibold text-slate-500">Wi-Fi 名称 (SSID)</label>
              <button
                type="button"
                onClick={() => {
                  setShowPfScan((v) => !v)
                  if (!showPfScan && onScanNearby) onScanNearby()
                }}
                className="inline-flex items-center gap-1 rounded-full bg-[#e6f2fc] px-2.5 py-0.5 text-[11px] font-bold text-[#0f6cbd]"
              >
                <Radar className={`h-3 w-3 ${scanning ? 'animate-spin' : ''}`} />
                <span>{scanning ? '扫描中...' : '扫描周边 Wi-Fi'}</span>
              </button>
            </div>
            <input
              type="text"
              value={pfSsid}
              onChange={(e) => setPfSsid(e.target.value)}
              placeholder="例如：HUAWEI-01"
              className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px] outline-none focus:border-[#0f6cbd] focus:bg-white"
            />
            {showPfScan && (
              <div className="mt-1.5 max-h-[150px] divide-y divide-slate-900/6 overflow-y-auto rounded-xl border border-slate-900/10 bg-slate-50">
                {(status.nearbyAps || status.visibleKnown || []).length > 0 ? (
                  (status.nearbyAps || status.visibleKnown || []).map((ap) => (
                    <button
                      key={ap.ssid}
                      type="button"
                      onClick={() => {
                        setPfSsid(ap.ssid)
                        setShowPfScan(false)
                      }}
                      className="flex w-full items-center justify-between px-3 py-2 text-left text-[13px] active:bg-white"
                    >
                      <span className="flex min-w-0 items-center gap-1.5 font-semibold text-slate-800">
                        <Wifi className="h-3.5 w-3.5 shrink-0 text-[#0f6cbd]" />
                        <span className="truncate">{ap.ssid}</span>
                      </span>
                      <span className="num flex shrink-0 items-center gap-1.5 text-[11px] text-slate-500">
                        {ap.rssi >= -55 && (
                          <span className="rounded bg-emerald-100 px-1.5 py-0.5 text-[10px] font-bold text-emerald-700">
                            近场
                          </span>
                        )}
                        {ap.rssi} dBm
                      </span>
                    </button>
                  ))
                ) : (
                  <div className="py-3 text-center text-[12px] text-slate-400">暂未扫到周边 2.4G Wi-Fi</div>
                )}
              </div>
            )}

            <label className="mt-3 mb-1 block text-[12px] font-semibold text-slate-500">
              Wi-Fi 密码
            </label>
            <input
              type="password"
              value={pfPass}
              onChange={(e) => setPfPass(e.target.value)}
              placeholder={pfHasPass ? '已保存，留空不修改' : '选填'}
              className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px] outline-none focus:border-[#0f6cbd] focus:bg-white"
            />

            <div className="mt-4 space-y-2">
              <button
                type="button"
                onClick={() => {
                  const ssid = pfSsid.trim()
                  if (!ssid) return
                  onSaveProfile(sheet.index, {
                    name: pfName.trim() || ssid,
                    ssid,
                    wifiPass: pfPass,
                    hasPass: Boolean(pfPass || pfHasPass),
                  })
                  onClose()
                }}
                className="h-11.5 w-full rounded-2xl bg-[#182026] text-[14px] font-bold text-white"
              >
                保存
              </button>
              {sheet.index >= 0 && (
                <button
                  type="button"
                  onClick={() =>
                    setConfirmDelete({
                      kind: 'profile',
                      index: sheet.index,
                      title: '确认删除档案？',
                      message: `删除「${pfName.trim() || pfSsid}」后需重新识别或手动添加。`,
                    })
                  }
                  className="h-11 w-full rounded-2xl bg-red-50 text-[13.5px] font-bold text-red-600"
                >
                  删除此档案
                </button>
              )}
            </div>
          </div>
        )}

        {/* 4. 电源保护与自动充电抽屉 */}
        {sheet?.type === 'power' && (
          <div>
            <div className="mb-3 flex items-center justify-between">
              <div className="text-[17px] font-bold text-slate-900">电源保护与自动充电</div>
              <button
                type="button"
                onClick={onClose}
                className="flex h-8 w-8 items-center justify-center rounded-full bg-slate-100 text-slate-500"
              >
                <X className="h-4 w-4" />
              </button>
            </div>

            <div className="mb-3 flex items-center justify-between border-b border-slate-900/8 pb-3">
              <div>
                <div className="text-[14px] font-bold text-slate-900">落座自动识别 SSID</div>
                <div className="text-[12px] text-slate-500">插入新随身 Wi-Fi 自动触发认槽</div>
              </div>
              <Toggle checked={autoDisc} onChange={() => setAutoDisc((v) => !v)} />
            </div>

            <div className="grid grid-cols-2 gap-2.5">
              <div>
                <label className="mb-1 block text-[12px] font-semibold text-slate-500">
                  最大并发充 (1-6)
                </label>
                <input
                  type="number"
                  min={1}
                  max={6}
                  value={maxChg}
                  onChange={(e) => setMaxChg(Number(e.target.value))}
                  className="num h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px]"
                />
              </div>
              <div>
                <label className="mb-1 block text-[12px] font-semibold text-slate-500">
                  落座自动充 (分)
                </label>
                <input
                  type="number"
                  min={0}
                  max={180}
                  value={insMin}
                  onChange={(e) => setInsMin(Number(e.target.value))}
                  className="num h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px]"
                />
              </div>
              <div>
                <label className="mb-1 block text-[12px] font-semibold text-slate-500">
                  满电截止 (%)
                </label>
                <input
                  type="number"
                  min={60}
                  max={100}
                  value={cutoffPct}
                  onChange={(e) => setCutoffPct(Number(e.target.value))}
                  className="num h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px]"
                />
              </div>
              <div>
                <label className="mb-1 block text-[12px] font-semibold text-slate-500">
                  低电补电 (%)
                </label>
                <input
                  type="number"
                  min={5}
                  max={70}
                  value={lowPct}
                  onChange={(e) => setLowPct(Number(e.target.value))}
                  className="num h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[14px]"
                />
              </div>
            </div>

            <button
              type="button"
              onClick={() => {
                onSavePower({
                  autoDiscoverOnInsert: autoDisc,
                  maxConcurrent: maxChg,
                  onInsertMin: insMin,
                  chargeCutoffPct: cutoffPct,
                  lowBattChargePct: lowPct,
                })
                onClose()
              }}
              className="mt-4 h-11.5 w-full rounded-2xl bg-[#182026] text-[14px] font-bold text-white"
            >
              保存电源设置
            </button>
          </div>
        )}

        {/* 5. Wi-Fi 访问与配网口令抽屉 */}
        {sheet?.type === 'net' && (
          <div>
            <div className="mb-3 flex items-center justify-between">
              <div className="text-[17px] font-bold text-slate-900">Wi-Fi 访问与配网口令</div>
              <button
                type="button"
                onClick={onClose}
                className="flex h-8 w-8 items-center justify-center rounded-full bg-slate-100 text-slate-500"
              >
                <X className="h-4 w-4" />
              </button>
            </div>

            <div className="mb-3 rounded-2xl border border-[#0f6cbd]/15 bg-[#e6f2fc] p-3 text-[12px] leading-relaxed text-[#0a4c86]">
              <b>两种手机直连方式：</b>
              <div>① 手机直连工作台热点 <b>WifiRack-AP</b>（密码 12345678）→ 浏览器打开 <b>http://192.168.4.1</b></div>
              <div>② 配好办公室 Wi-Fi 后，手机同局域网打开 <b>http://wifirack.local</b>（可添加到主屏幕全屏使用）</div>
            </div>

            <div className="mb-1 flex items-center justify-between">
              <label className="text-[12px] font-semibold text-slate-500">
                办公室路由器 Wi-Fi (2.4G)
              </label>
              <button
                type="button"
                onClick={() => {
                  setShowNetScan((v) => !v)
                  if (!showNetScan && onScanNearby) onScanNearby()
                }}
                className="inline-flex items-center gap-1 rounded-full bg-[#e6f2fc] px-2.5 py-0.5 text-[11px] font-bold text-[#0f6cbd]"
              >
                <Radar className={`h-3 w-3 ${scanning ? 'animate-spin' : ''}`} />
                <span>{scanning ? '扫描中...' : '扫描选择'}</span>
              </button>
            </div>
            <div className="grid grid-cols-2 gap-2">
              <input
                type="text"
                value={wifiSsid}
                onChange={(e) => setWifiSsid(e.target.value)}
                placeholder="路由器 SSID"
                className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[13.5px]"
              />
              <input
                type="password"
                value={wifiPass}
                onChange={(e) => setWifiPass(e.target.value)}
                placeholder="路由器密码"
                className="h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[13.5px]"
              />
            </div>
            {showNetScan && (
              <div className="mt-1.5 max-h-[140px] divide-y divide-slate-900/6 overflow-y-auto rounded-xl border border-slate-900/10 bg-slate-50">
                {(status.nearbyAps || []).length > 0 ? (
                  (status.nearbyAps || []).map((ap) => (
                    <button
                      key={ap.ssid}
                      type="button"
                      onClick={() => {
                        setWifiSsid(ap.ssid)
                        setShowNetScan(false)
                      }}
                      className="flex w-full items-center justify-between px-3 py-2 text-left text-[13px] active:bg-white"
                    >
                      <span className="flex min-w-0 items-center gap-1.5 font-semibold text-slate-800">
                        <Wifi className="h-3.5 w-3.5 shrink-0 text-[#0f6cbd]" />
                        <span className="truncate">{ap.ssid}</span>
                      </span>
                      <span className="num shrink-0 text-[11px] text-slate-500">{ap.rssi} dBm</span>
                    </button>
                  ))
                ) : (
                  <div className="py-3 text-center text-[12px] text-slate-400">暂未扫到周边 2.4G Wi-Fi</div>
                )}
              </div>
            )}
            <button
              type="button"
              onClick={() => {
                if (!wifiSsid.trim()) return
                onSaveWifi(wifiSsid.trim(), wifiPass)
                onClose()
              }}
              className="mt-2 h-10 w-full rounded-xl bg-[#e6f2fc] text-[13.5px] font-bold text-[#0f6cbd]"
            >
              保存路由器 Wi-Fi 并重连
            </button>

            <label className="mt-3.5 mb-1 block text-[12px] font-semibold text-slate-500">
              工作台地址（选填，内置网页留空即可）
            </label>
            <input
              type="text"
              value={hostUrl}
              onChange={(e) => setHostUrl(e.target.value)}
              placeholder="留空同源直连，或填 http://192.168.4.1"
              className="num h-11 w-full rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[13px]"
            />

            <label className="mt-3 mb-1 block text-[12px] font-semibold text-slate-500">
              API Bearer Token（EXE 联调口令）
            </label>
            <div className="flex gap-2">
              <input
                type="text"
                value={tokenVal}
                onChange={(e) => setTokenVal(e.target.value)}
                className="num h-11 flex-1 rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[13px]"
              />
              <button
                type="button"
                onClick={() => {
                  onSaveConnection(hostUrl, tokenVal)
                  onClose()
                }}
                className="h-11 rounded-xl bg-[#182026] px-4 text-[13.5px] font-bold text-white"
              >
                保存
              </button>
            </div>
          </div>
        )}
      </div>
    </Sheet>

    {/* iOS 风格删除二次确认弹窗 */}
    {confirmDelete && (
      <div
        className="fixed inset-0 z-[200] flex items-center justify-center bg-slate-900/45 px-6 backdrop-blur-[2px]"
        onClick={() => setConfirmDelete(null)}
      >
        <div
          className="w-full max-w-[290px] overflow-hidden rounded-[20px] bg-white/96 text-center shadow-[0_20px_50px_rgba(15,23,42,0.28)] backdrop-blur-xl"
          onClick={(e) => e.stopPropagation()}
        >
          <div className="px-5 pt-5 pb-4">
            <div className="text-[16px] font-bold text-slate-900">{confirmDelete.title}</div>
            <div className="mt-1.5 text-[13px] leading-relaxed text-slate-500">
              {confirmDelete.message}
            </div>
          </div>
          <div className="grid grid-cols-2 border-t border-slate-900/10">
            <button
              type="button"
              onClick={() => setConfirmDelete(null)}
              className="h-11.5 border-r border-slate-900/10 text-[15px] font-medium text-slate-600 active:bg-slate-100"
            >
              取消
            </button>
            <button
              type="button"
              onClick={() => {
                if (confirmDelete.kind === 'profile') {
                  onDeleteProfile(confirmDelete.index)
                } else {
                  onDeleteSchedule(confirmDelete.index)
                }
                setConfirmDelete(null)
                onClose()
              }}
              className="h-11.5 text-[15px] font-bold text-red-600 active:bg-red-50"
            >
              确认删除
            </button>
          </div>
        </div>
      </div>
    )}
    </>
  )
}
