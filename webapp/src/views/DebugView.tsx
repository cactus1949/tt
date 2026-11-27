import { useState } from 'react'
import { Segmented, SegmentedButton } from 'konsta/react'
import type { DebugSubTab, RackStatus, SelfTestResult } from '../types'
import { estStrokeMm } from '../utils/format'

interface Props {
  status: RackStatus
  isLive: boolean
  ukeyPresent: boolean[]
  activeJobMsg: string
  lastSelfTest: SelfTestResult | null
  onClearJob: () => void
  onWakeBySsid: (ssid: string) => void
  onDiscoverAll: () => void
  onScan: () => void
  onPressSlot: (id: number, mode: 'short' | 'long') => void
  onChargeSlot: (id: number) => void
  onBatterySlot: (id: number) => void
  onCalibrateSlot: (id: number, restDeg: number, pressDeg: number) => void
  onSelfTest: () => void
  onSimToggleWifi: (id: number) => void
  onSimToggleUkey: (id: number) => void
}

export default function DebugView({
  status,
  isLive,
  ukeyPresent,
  activeJobMsg,
  lastSelfTest,
  onClearJob,
  onWakeBySsid,
  onDiscoverAll,
  onScan,
  onPressSlot,
  onChargeSlot,
  onBatterySlot,
  onCalibrateSlot,
  onSelfTest,
  onSimToggleWifi,
  onSimToggleUkey,
}: Props) {
  const [sub, setSub] = useState<DebugSubTab>('rpc')
  const [focusSlot, setFocusSlot] = useState(1)
  const [ssidInput, setSsidInput] = useState('')
  const [calDraft, setCalDraft] = useState<Record<number, { rest: number; press: number }>>({})

  const slot = status.slots[focusSlot - 1]
  const curRest = calDraft[focusSlot]?.rest ?? slot.restDeg
  const curPress = calDraft[focusSlot]?.press ?? slot.pressDeg

  const st: SelfTestResult = lastSelfTest || {
    pca9685: true,
    ds3231: status.rtcOk,
    oled: true,
    ina1: status.ina1Ok,
    ina2: status.ina2Ok,
    mcp23017: status.mcpOk ?? true,
    busVolts: Number(status.busVolts).toFixed(2),
  }

  return (
    <div className="space-y-3 px-3.5 pt-2 pb-12">
      {activeJobMsg && (
        <div className="flex items-center justify-between gap-2 rounded-2xl border border-[#0f6cbd]/20 bg-[#e6f2fc] px-3.5 py-2.5 text-[12px] font-semibold text-[#0b4f8a]">
          <span className="truncate">{activeJobMsg}</span>
          <button
            type="button"
            onClick={onClearJob}
            className="shrink-0 rounded-lg bg-[#0f6cbd]/15 px-2.5 py-1 text-[11px] font-bold"
          >
            关闭
          </button>
        </div>
      )}

      {/* 4 分段子菜单：彻底解决调试功能多、翻不到的问题 */}
      <Segmented strong rounded>
        {(
          [
            ['rpc', '接口联调'],
            ['cal', '舵机标定'],
            ['hw', '硬件自检'],
            ['log', '运行日志'],
          ] as const
        ).map(([k, label]) => (
          <SegmentedButton key={k} active={sub === k} onClick={() => setSub(k)}>
            {label}
          </SegmentedButton>
        ))}
      </Segmented>

      {/* 子页 1：接口联调 & 3D 实时插拔仿真 */}
      {sub === 'rpc' && (
        <>
          <section className="rounded-[18px] border border-slate-900/8 bg-white p-4 shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
            <div className="text-[15px] font-bold text-slate-900">按 SSID 动态唤醒联调</div>
            <div className="mt-0.5 text-[12px] text-slate-500">
              模拟 EXE 调用 POST /api/wake，无需指定槽位号
            </div>
            {status.profiles.length > 0 && (
              <div className="mt-2.5 flex flex-wrap gap-1.5">
                {status.profiles.map((p) => (
                  <button
                    key={p.ssid}
                    type="button"
                    onClick={() => setSsidInput(p.ssid)}
                    className={`rounded-full border px-2.5 py-1 text-[12px] font-semibold ${
                      ssidInput === p.ssid
                        ? 'border-[#0f6cbd]/40 bg-[#e6f2fc] text-[#0f6cbd]'
                        : 'border-slate-900/12 bg-slate-50 text-slate-700'
                    }`}
                  >
                    {p.name}
                  </button>
                ))}
              </div>
            )}
            <div className="mt-2.5 flex gap-2">
              <input
                type="text"
                value={ssidInput}
                onChange={(e) => setSsidInput(e.target.value)}
                placeholder="输入 SSID 或场站名"
                className="h-11 flex-1 rounded-xl border border-slate-900/12 bg-slate-50 px-3 text-[13.5px] outline-none focus:border-[#0f6cbd] focus:bg-white"
              />
              <button
                type="button"
                onClick={() => onWakeBySsid(ssidInput)}
                className="h-11 shrink-0 rounded-xl bg-[#0f6cbd] px-4 text-[13.5px] font-bold text-white active:scale-95 transition-transform"
              >
                唤醒
              </button>
            </div>
            <div className="mt-2.5 grid grid-cols-2 gap-2">
              <button
                type="button"
                onClick={onDiscoverAll}
                className="h-9.5 rounded-xl bg-[#e6f2fc] text-[12.5px] font-bold text-[#0f6cbd]"
              >
                全槽动态认槽
              </button>
              <button
                type="button"
                onClick={onScan}
                className="h-9.5 rounded-xl border border-slate-900/12 bg-white text-[12.5px] font-semibold text-slate-700"
              >
                扫描周边热点
              </button>
            </div>
          </section>

          {!isLive && (
            <section className="rounded-[18px] border border-slate-900/8 bg-white p-4 shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
              <div className="text-[15px] font-bold text-slate-900">3D 视图实时插拔仿真</div>
              <div className="mt-0.5 mb-2 text-[12px] text-slate-500">
                拔插随身 Wi-Fi 或 UKey 后回到「首页」可看 3D 实时同步动画
              </div>
              <div className="divide-y divide-slate-900/6">
                {status.slots.map((x, idx) => (
                  <div key={x.id} className="flex items-center justify-between gap-2 py-2.5">
                    <div className="min-w-0">
                      <div className="num text-[13.5px] font-bold text-slate-900">
                        槽 {x.id} · {x.present ? x.name : '空槽'}
                      </div>
                      <div className="text-[11.5px] text-slate-500">
                        {x.present ? (x.wifiOnline ? 'Wi-Fi 可搜到' : '休眠搜不到') : '空槽'} · UKey{' '}
                        {ukeyPresent[idx] ? '已插' : '未插'}
                      </div>
                    </div>
                    <div className="flex shrink-0 gap-1.5">
                      <button
                        type="button"
                        onClick={() => onSimToggleWifi(x.id)}
                        className={`h-8.5 rounded-lg px-2.5 text-[12px] font-bold ${
                          x.present
                            ? 'bg-emerald-50 text-emerald-700'
                            : 'border border-slate-900/12 bg-white text-slate-600'
                        }`}
                      >
                        Wi-Fi {x.present ? '拔' : '插'}
                      </button>
                      <button
                        type="button"
                        onClick={() => onSimToggleUkey(x.id)}
                        className={`h-8.5 rounded-lg px-2.5 text-[12px] font-bold ${
                          ukeyPresent[idx]
                            ? 'bg-[#e6f2fc] text-[#0f6cbd]'
                            : 'border border-slate-900/12 bg-white text-slate-600'
                        }`}
                      >
                        UKey {ukeyPresent[idx] ? '拔' : '插'}
                      </button>
                    </div>
                  </div>
                ))}
              </div>
            </section>
          )}
        </>
      )}

      {/* 子页 2：单槽舵机标定与点动 */}
      {sub === 'cal' && (
        <section className="rounded-[18px] border border-slate-900/8 bg-white p-4 shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
          <div className="mb-2.5">
            <div className="text-[15px] font-bold text-slate-900">单槽点动与舵机标定</div>
            <div className="num text-[12px] text-slate-500">
              槽 {slot.id} · {slot.present ? slot.name : '空槽'}
              {slot.ssid ? ` (${slot.ssid})` : ''}
            </div>
          </div>

          <div className="mb-3 grid grid-cols-6 gap-1 rounded-xl border border-slate-900/8 bg-slate-100 p-1">
            {status.slots.map((x) => (
              <button
                key={x.id}
                type="button"
                onClick={() => setFocusSlot(x.id)}
                className={`relative h-9 rounded-lg text-[13px] font-bold transition-all ${
                  focusSlot === x.id
                    ? 'bg-white text-slate-900 shadow-sm'
                    : 'text-slate-500'
                }`}
              >
                {x.id}
                <i
                  className={`absolute top-1.5 right-1.5 h-1.5 w-1.5 rounded-full ${
                    x.present ? (x.wifiOnline ? 'bg-emerald-500' : 'bg-amber-500') : 'bg-slate-300'
                  }`}
                />
              </button>
            ))}
          </div>

          <div className="mb-3 grid grid-cols-2 gap-2">
            <button
              type="button"
              disabled={!slot.present}
              onClick={() => onPressSlot(slot.id, 'short')}
              className="h-9.5 rounded-xl border border-slate-900/12 bg-white text-[13px] font-semibold text-slate-800 disabled:opacity-40"
            >
              短按唤醒
            </button>
            <button
              type="button"
              disabled={!slot.present}
              onClick={() => onPressSlot(slot.id, 'long')}
              className="h-9.5 rounded-xl border border-slate-900/12 bg-white text-[13px] font-semibold text-slate-800 disabled:opacity-40"
            >
              长按 3.2s
            </button>
            <button
              type="button"
              disabled={!slot.present}
              onClick={() => onChargeSlot(slot.id)}
              className={`h-9.5 rounded-xl text-[13px] font-semibold disabled:opacity-40 ${
                slot.charging
                  ? 'bg-amber-50 text-amber-700'
                  : 'border border-slate-900/12 bg-white text-slate-800'
              }`}
            >
              {slot.charging ? '停止充电' : '强制充电'}
            </button>
            <button
              type="button"
              disabled={!slot.present}
              onClick={() => onBatterySlot(slot.id)}
              className="h-9.5 rounded-xl border border-slate-900/12 bg-white text-[13px] font-semibold text-slate-800 disabled:opacity-40"
            >
              读 HiLink 电量
            </button>
          </div>

          <div className="space-y-2.5">
            <div className="rounded-xl border border-slate-900/6 bg-slate-50 px-3 py-2.5">
              <div className="mb-1 flex justify-between text-[12.5px]">
                <span className="text-slate-600">缩回待机角</span>
                <b className="num text-slate-900">{curRest}°</b>
              </div>
              <input
                type="range"
                min={0}
                max={180}
                value={curRest}
                onChange={(e) =>
                  setCalDraft((prev) => ({
                    ...prev,
                    [focusSlot]: { rest: Number(e.target.value), press: curPress },
                  }))
                }
                className="w-full accent-[#182026]"
              />
            </div>

            <div className="rounded-xl border border-slate-900/6 bg-slate-50 px-3 py-2.5">
              <div className="mb-1 flex justify-between text-[12.5px]">
                <span className="text-slate-600">按下角度</span>
                <b className="num text-slate-900">
                  {curPress}° · 推程约 {estStrokeMm(curRest, curPress)}mm
                </b>
              </div>
              <input
                type="range"
                min={0}
                max={180}
                value={curPress}
                onChange={(e) =>
                  setCalDraft((prev) => ({
                    ...prev,
                    [focusSlot]: { rest: curRest, press: Number(e.target.value) },
                  }))
                }
                className="w-full accent-[#182026]"
              />
            </div>

            <button
              type="button"
              onClick={() => onCalibrateSlot(focusSlot, curRest, curPress)}
              className="h-11 w-full rounded-xl bg-[#182026] text-[14px] font-bold text-white active:scale-[0.98] transition-transform"
            >
              保存标定并测试按压
            </button>
          </div>
        </section>
      )}

      {/* 子页 3：装机硬件自检 */}
      {sub === 'hw' && (
        <section className="rounded-[18px] border border-slate-900/8 bg-white p-4 shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
          <div className="text-[15px] font-bold text-slate-900">装机硬件自检</div>
          <div className="mt-0.5 text-[12px] text-slate-500">
            检测 PCA9685 / DS3231 / OLED / INA3221 ×2 / MCP23017 6 键灯板与 5V 母线
          </div>

          <div className="my-3 grid grid-cols-3 gap-2">
            {(
              [
                ['5V 母线', `${st.busVolts}V`, Number(st.busVolts) >= 4.75],
                ['DS3231', st.ds3231 ? '正常' : '缺失', Boolean(st.ds3231)],
                ['INA3221', st.ina1 && st.ina2 ? '双路正常' : '异常', Boolean(st.ina1 && st.ina2)],
                ['PCA9685', st.pca9685 ? '正常' : '缺失', Boolean(st.pca9685)],
                ['MCP23017', st.mcp23017 ? '正常' : '缺失', Boolean(st.mcp23017)],
                ['OLED 屏', st.oled ? '正常' : '缺失', Boolean(st.oled)],
              ] as const
            ).map(([k, v, ok]) => (
              <div key={k} className="rounded-xl border border-slate-900/6 bg-slate-50 p-2.5">
                <div className="text-[11px] text-slate-500">{k}</div>
                <div
                  className={`num mt-0.5 truncate text-[13px] font-bold ${
                    ok ? 'text-emerald-600' : 'text-red-600'
                  }`}
                >
                  {v}
                </div>
              </div>
            ))}
          </div>

          <button
            type="button"
            onClick={onSelfTest}
            className="h-11 w-full rounded-xl bg-[#182026] text-[14px] font-bold text-white active:scale-[0.98] transition-transform"
          >
            一键硬件自检
          </button>
        </section>
      )}

      {/* 子页 4：运行日志 */}
      {sub === 'log' && (
        <section className="rounded-[18px] border border-slate-900/8 bg-white p-4 shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
          <div className="mb-2.5 flex items-center justify-between">
            <div className="text-[15px] font-bold text-slate-900">实时运行日志</div>
            <span className="num rounded-full bg-slate-100 px-2.5 py-0.5 text-[11px] font-semibold text-slate-600">
              {status.logs.length} 条
            </span>
          </div>
          <div className="max-h-[380px] overflow-auto rounded-xl bg-[#141a1f] p-3 font-mono text-[11.5px] leading-relaxed text-slate-300">
            {status.logs.map((line, i) => (
              <div key={i} className="border-b border-white/5 py-1 last:border-b-0">
                {line}
              </div>
            ))}
          </div>
        </section>
      )}
    </div>
  )
}
