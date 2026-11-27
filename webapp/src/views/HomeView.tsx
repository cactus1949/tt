import { Toggle } from 'konsta/react'
import { AlertCircle, Minus, Plus, Power, Wifi, WifiOff, Zap } from 'lucide-react'
import type { RackStatus, ScheduleRule, SlotState } from '../types'
import { formatDays, formatStationsScope, shortSlotName } from '../utils/format'
import Rack3DView from '../components/Rack3DView'

interface Props {
  status: RackStatus
  ukeyPresent: boolean[]
  selectedSlot: number
  schedules: ScheduleRule[]
  onSelectSlot: (id: number) => void
  onWakeSlot: (id: number) => void
  onWakeAll: () => void
  onAddSchedule: () => void
  onToggleSchedule: (idx: number, en: boolean) => void
  onEditSchedule: (idx: number) => void
}

function slotCardStyle(s: SlotState): string {
  if (!s.present) {
    return 'bg-slate-900/[0.025] border-[1.5px] border-dashed border-slate-900/15 shadow-inner'
  }
  if (s.fault) {
    return 'bg-gradient-to-b from-red-50 to-red-100 border-[1.5px] border-red-400/60'
  }
  if (s.pressing) {
    return 'slot-sheen bg-gradient-to-b from-sky-50 to-sky-100 border-[1.5px] border-sky-400/70 shadow-[0_4px_16px_rgba(14,165,233,0.22)]'
  }
  if (s.wifiOnline) {
    return 'bg-gradient-to-b from-emerald-50 to-emerald-100/90 border-[1.5px] border-emerald-500/55 shadow-[0_6px_18px_rgba(16,185,129,0.2)]'
  }
  return 'bg-white border-[1.5px] border-slate-900/10 shadow-[0_3px_10px_rgba(15,23,42,0.055)]'
}

export default function HomeView({
  status,
  ukeyPresent,
  selectedSlot,
  schedules,
  onSelectSlot,
  onWakeSlot,
  onWakeAll,
  onAddSchedule,
  onToggleSchedule,
  onEditSchedule,
}: Props) {
  return (
    <div className="space-y-3 px-3.5 pb-28">
      {/* 1. 无框极简 3D 硬件实景视图（纯状态同步展示 + 自由旋转，无点击误触） */}
      <Rack3DView
        slots={status.slots}
        ukeyPresent={ukeyPresent}
        busVolts={Number(status.busVolts)}
        timeStr={status.time}
      />

      {/* 2. 状态图例 + 一键全唤快捷条（z-10 确保覆盖 3D 下方透明安全区不误触） */}
      <div className="relative z-10 flex items-center justify-between px-0.5">
        <div className="flex items-center gap-2.5 text-[11.5px] font-semibold text-slate-500">
          <span className="inline-flex items-center gap-1">
            <i className="h-2 w-2 rounded-full bg-emerald-500" />
            可搜到
          </span>
          <span className="inline-flex items-center gap-1">
            <i className="h-2 w-2 rounded-full bg-slate-400" />
            搜不到
          </span>
          <span className="inline-flex items-center gap-1">
            <i className="h-2 w-2 rounded-full border border-dashed border-slate-400 bg-slate-200" />
            空槽
          </span>
        </div>
        <button
          type="button"
          onClick={onWakeAll}
          className="inline-flex h-9 items-center gap-1.5 rounded-full bg-[#182026] px-3.5 text-[12.5px] font-semibold text-white shadow-[0_4px_12px_rgba(24,32,38,0.22)] active:scale-95 transition-transform"
        >
          <Power className="h-3.5 w-3.5" strokeWidth={2.5} />
          <span>一键全唤</span>
        </button>
      </div>

      {/* 3. 横排 6 槽物理阵列（不展示 SSID，清晰区分：空槽 / 搜不到 / 唤醒中 / 可搜到） */}
      <section className="grid grid-cols-6 gap-1.5">
        {status.slots.map((s) => {
          const isOnline = s.present && s.wifiOnline
          const isFocused = selectedSlot === s.id

          return (
            <article
              key={s.id}
              onClick={() => onSelectSlot(s.id)}
              className={`relative flex min-h-[144px] cursor-pointer flex-col items-center justify-between overflow-hidden rounded-2xl px-0.5 py-2 transition-all duration-150 select-none active:scale-[0.96] ${slotCardStyle(
                s,
              )} ${isFocused ? 'ring-2 ring-[#0f6cbd] ring-offset-1' : ''}`}
            >
              {/* 顶部：槽号 + 充电闪电 */}
              <div
                className={`num relative z-10 flex items-center gap-0.5 text-[10.5px] font-bold ${
                  isOnline
                    ? 'text-emerald-700'
                    : s.present
                      ? 'text-slate-500'
                      : 'text-slate-400'
                }`}
              >
                <span>0{s.id}</span>
                {s.present && s.charging && (
                  <Zap className="h-3 w-3 fill-amber-500 text-amber-500 animate-pulse" />
                )}
              </div>

              {/* 中上：双态 Wi-Fi 可搜到 / 搜不到 图标 */}
              <div
                className={`relative z-10 flex h-9 w-9 items-center justify-center rounded-full ${
                  !s.present
                    ? 'text-slate-300'
                    : s.fault
                      ? 'bg-red-500/15 text-red-600'
                      : s.pressing
                        ? 'bg-sky-500/20 text-sky-600 animate-pulse'
                        : s.wifiOnline
                          ? 'wifi-ripple bg-emerald-500/20 text-emerald-600'
                          : 'bg-slate-100 text-slate-400'
                }`}
              >
                {!s.present ? (
                  <Minus className="h-4 w-4" />
                ) : s.fault ? (
                  <AlertCircle className="h-4 w-4" />
                ) : s.wifiOnline || s.pressing ? (
                  <Wifi className="h-[18px] w-[18px]" strokeWidth={2.4} />
                ) : (
                  <WifiOff className="h-[17px] w-[17px]" strokeWidth={2.2} />
                )}
              </div>

              {/* 中下：精简站名（无 SSID 干扰） */}
              <div
                className={`relative z-10 line-clamp-2 flex min-h-[24px] w-full items-center justify-center text-center text-[10.5px] leading-[1.2] tracking-[-0.025em] ${
                  !s.present
                    ? 'font-medium text-slate-400'
                    : isOnline
                      ? 'font-bold text-emerald-950'
                      : 'font-bold text-slate-800'
                }`}
              >
                {shortSlotName(s)}
              </div>

              {/* 底部：单键唤醒圆钮 */}
              <button
                type="button"
                disabled={!s.present}
                aria-label={`唤醒槽 ${s.id}`}
                onClick={(e) => {
                  e.stopPropagation()
                  onWakeSlot(s.id)
                }}
                className={`relative z-20 flex h-9 w-9 items-center justify-center rounded-full transition-transform active:scale-90 ${
                  !s.present
                    ? 'pointer-events-none border border-dashed border-slate-900/15 text-slate-300'
                    : s.fault
                      ? 'bg-red-600 text-white'
                      : s.pressing
                        ? 'bg-sky-600 text-white'
                        : s.wifiOnline
                          ? 'bg-emerald-500 text-white shadow-[0_3px_10px_rgba(16,185,129,0.4)]'
                          : 'bg-[#182026] text-white shadow-[0_3px_8px_rgba(24,32,38,0.26)]'
                }`}
              >
                <Power className="h-4 w-4" strokeWidth={2.4} />
              </button>
            </article>
          )
        })}
      </section>

      {/* 4. 定时唤醒（直接整合在首页下方，按场站配置，右上角直接新增） */}
      <section className="pt-1">
        <div className="mb-2 flex items-center justify-between px-1">
          <span className="text-[13.5px] font-bold text-slate-800">定时唤醒</span>
          <button
            type="button"
            onClick={onAddSchedule}
            className="inline-flex items-center gap-0.5 rounded-full bg-[#e6f2fc] px-2.5 py-1 text-[12px] font-bold text-[#0f6cbd] active:scale-95 transition-transform"
          >
            <Plus className="h-3.5 w-3.5" strokeWidth={2.5} />
            <span>新增</span>
          </button>
        </div>

        {schedules.length > 0 ? (
          <div className="space-y-2">
            {schedules.map((rule, idx) => (
              <div
                key={rule.id}
                onClick={() => onEditSchedule(idx)}
                className={`flex cursor-pointer items-center justify-between rounded-[18px] border border-slate-900/8 bg-white px-4 py-3 shadow-[0_2px_10px_rgba(15,23,42,0.04)] transition-all active:scale-[0.985] ${
                  rule.en ? 'opacity-100' : 'opacity-60'
                }`}
              >
                <div className="min-w-0 pr-3">
                  <div className="num text-[24px] leading-tight font-bold tracking-tight text-slate-900">
                    {rule.time}
                  </div>
                  <div className="mt-0.5 truncate text-[12px] text-slate-500">
                    {formatDays(rule.days)} · {formatStationsScope(rule, status.profiles)}
                    {rule.label ? ` · ${rule.label}` : ''}
                  </div>
                </div>
                <div onClick={(e) => e.stopPropagation()}>
                  <Toggle
                    checked={rule.en}
                    onChange={() => onToggleSchedule(idx, !rule.en)}
                  />
                </div>
              </div>
            ))}
          </div>
        ) : (
          <button
            type="button"
            onClick={onAddSchedule}
            className="flex w-full items-center justify-between rounded-2xl border border-dashed border-slate-900/15 bg-white/80 px-4 py-3.5 text-[12.5px] text-slate-500"
          >
            <span>暂无定时唤醒计划</span>
            <span className="font-semibold text-[#0f6cbd]">+ 新增 →</span>
          </button>
        )}
      </section>
    </div>
  )
}
