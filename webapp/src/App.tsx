import { useCallback, useEffect, useRef, useState } from 'react'
import { App as KonstaApp, Page, Tabbar, TabbarLink } from 'konsta/react'
import { ArrowLeft, Home, RefreshCw, Settings } from 'lucide-react'
import {
  createInitialMockStatus,
  createInitialScheduleRules,
  hydrateSchedulesFromStatus,
  rackApi,
  setStoredHost,
  setStoredToken,
} from './api/client'
import type { KnownProfile, MainTab, RackStatus, ScheduleRule, SelfTestResult } from './types'
import HomeView from './views/HomeView'
import MineView from './views/MineView'
import ProfilesView from './views/ProfilesView'
import DebugView from './views/DebugView'
import AppSheets, { type ActiveSheet } from './components/AppSheets'

const SIM_HIDDEN_SSIDS: Record<number, string> = {
  1: 'HUAWEI-01',
  2: 'HUAWEI-02',
  3: 'HUAWEI-03',
  4: 'HUAWEI-04',
  5: 'HUAWEI-05',
  6: 'HUAWEI-06',
}

export default function App() {
  const [tab, setTab] = useState<MainTab>('home')
  const [isLive, setIsLive] = useState(false)
  const [status, setStatus] = useState<RackStatus>(() => createInitialMockStatus())
  const [ukeyPresent, setUkeyPresent] = useState<boolean[]>([true, true, true, true, false, false])
  const [schedules, setSchedules] = useState<ScheduleRule[]>(() => createInitialScheduleRules())
  const [selectedSlot, setSelectedSlot] = useState(0)
  const [sheet, setSheet] = useState<ActiveSheet>(null)
  const [activeJobMsg, setActiveJobMsg] = useState('')
  const [lastSelfTest, setLastSelfTest] = useState<SelfTestResult | null>(null)
  const [scanning, setScanning] = useState(false)
  const [toastMsg, setToastMsg] = useState('')
  const [toastOpen, setToastOpen] = useState(false)

  const toastTimerRef = useRef<number | null>(null)
  const schedSyncedRef = useRef(false)
  const sheetOpenRef = useRef(false)
  sheetOpenRef.current = Boolean(sheet)

  const showToast = useCallback((msg: string) => {
    setToastMsg(msg)
    setToastOpen(true)
    if (toastTimerRef.current) window.clearTimeout(toastTimerRef.current)
    toastTimerRef.current = window.setTimeout(() => setToastOpen(false), 2400)
  }, [])

  const pushLocalLog = useCallback((msg: string) => {
    const ts = new Date().toTimeString().slice(0, 8)
    setStatus((prev) => ({
      ...prev,
      logs: [`${ts}  ${msg}`, ...prev.logs].slice(0, 30),
    }))
  }, [])

  const refreshLive = useCallback(async (silent = true) => {
    if (window.location.protocol === 'file:') return
    try {
      const st = await rackApi.getStatus()
      if (st && Array.isArray(st.slots)) {
        setStatus(st)
        setIsLive(true)
        setUkeyPresent(
          st.slots.map((s) =>
            typeof s.ukeyPresent === 'boolean' ? s.ukeyPresent : Boolean(s.present || s.ssid),
          ),
        )
        if (!schedSyncedRef.current) {
          const parsed = hydrateSchedulesFromStatus(st)
          if (parsed) setSchedules(parsed)
          schedSyncedRef.current = true
        }
      }
    } catch {
      if (!silent) {
        // 保持仿真模式用于桌面/离线演示
      }
    }
  }, [])

  useEffect(() => {
    void refreshLive(false)
    const clockId = window.setInterval(() => {
      setStatus((prev) =>
        isLive ? prev : { ...prev, time: new Date().toTimeString().slice(0, 8) },
      )
    }, 1000)
    const pollId = window.setInterval(() => {
      if (isLive && !sheetOpenRef.current) void refreshLive(true)
    }, 3000)
    return () => {
      window.clearInterval(clockId)
      window.clearInterval(pollId)
    }
  }, [isLive, refreshLive])

  const pollJob = useCallback(
    async (jobId: number) => {
      for (let k = 0; k < 45; k++) {
        await new Promise((r) => setTimeout(r, 1000))
        try {
          const j = await rackApi.getJob(jobId)
          setActiveJobMsg(
            `任务 #${j.jobId} · ${j.message || j.status}${j.slotId ? ` (槽 ${j.slotId})` : ''}`,
          )
          await refreshLive(false)
          if (j.done) {
            showToast(
              j.online
                ? `Wi-Fi 可搜到：${j.targetName || j.targetSsid || `槽${j.slotId}`}`
                : j.message || j.status,
            )
            return
          }
        } catch {
          break
        }
      }
    },
    [refreshLive, showToast],
  )

  const handleScan = async () => {
    setScanning(true)
    try {
      if (isLive) {
        const st = await rackApi.scan()
        setStatus(st)
        showToast('已刷新 6 槽与 Wi-Fi 可搜状态')
      } else {
        await new Promise((r) => setTimeout(r, 320))
        pushLocalLog('已刷新 6 槽与周边热点状态')
        showToast('状态已刷新')
      }
    } catch (e) {
      showToast(`刷新失败：${e instanceof Error ? e.message : '网络异常'}`)
    } finally {
      setScanning(false)
    }
  }

  const handleWakeSlot = async (id: number) => {
    const target = status.slots[id - 1]
    if (!target || !target.present) return
    setSelectedSlot(id)
    if (isLive) {
      try {
        const st = await rackApi.wakeSlot(id)
        setStatus(st)
        showToast(`已触发槽 ${id} 智能唤醒`)
      } catch (e) {
        showToast(`唤醒失败：${e instanceof Error ? e.message : '请求异常'}`)
      }
      return
    }
    if (target.wifiOnline) {
      showToast(`${target.name} Wi-Fi 已可搜到，跳过按压防误关`)
      return
    }
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) =>
        s.id === id ? { ...s, pressing: true, fault: false, lastEvent: '唤醒并确认热点中...' } : s,
      ),
    }))
    window.setTimeout(() => {
      setStatus((prev) => {
        const nextSlots = prev.slots.map((s) => {
          if (s.id !== id) return s
          const ssid = s.ssid || SIM_HIDDEN_SSIDS[id] || ''
          const prof = prev.profiles.find((p) => p.ssid === ssid)
          return {
            ...s,
            ssid,
            name: prof ? prof.name : s.name,
            ssidVerified: Boolean(ssid),
            pressing: false,
            wifiOnline: true,
            rssi: -36 - Math.floor(Math.random() * 12),
            batteryPct: s.batteryPct >= 0 ? s.batteryPct : 72 + Math.floor(Math.random() * 20),
            lastEvent: '已唤醒 · Wi-Fi 可搜到',
          }
        })
        const updated = nextSlots[id - 1]
        const ts = new Date().toTimeString().slice(0, 8)
        showToast(`${updated.name} 已唤醒，Wi-Fi 可搜到`)
        return {
          ...prev,
          slots: nextSlots,
          logs: [`${ts}  槽 ${id} (${updated.name}) 已唤醒，Wi-Fi 可搜到`, ...prev.logs].slice(
            0,
            30,
          ),
        }
      })
    }, 750)
  }

  const handleWakeAll = async () => {
    if (isLive) {
      try {
        const st = await rackApi.wakeAll()
        setStatus(st)
        showToast('已下发全槽智能唤醒')
      } catch (e) {
        showToast(`全槽唤醒失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    const todo = status.slots.filter((s) => s.present && !s.wifiOnline)
    if (!todo.length) {
      showToast('全部在位设备的 Wi-Fi 均可搜到')
      return
    }
    showToast(`正在唤醒 ${todo.length} 台休眠设备...`)
    todo.forEach((s, i) => window.setTimeout(() => void handleWakeSlot(s.id), i * 260))
  }

  const handleDiscoverAll = async () => {
    if (isLive) {
      try {
        const j = await rackApi.discover()
        setActiveJobMsg(`全槽初始化认槽中 (#${j.jobId})...`)
        showToast('已开始初始化认槽')
        if (j.jobId) void pollJob(j.jobId)
      } catch (e) {
        showToast(`认槽失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setActiveJobMsg('正在逐槽识别随身 Wi-Fi 并写入档案...')
    window.setTimeout(() => {
      setStatus((prev) => {
        const profiles = [...prev.profiles]
        let foundCnt = 0
        const nextSlots = prev.slots.map((s) => {
          if (!s.present) return s
          const ssid = s.ssid || SIM_HIDDEN_SSIDS[s.id] || ''
          if (!ssid) return s
          let prof = profiles.find((p) => p.ssid === ssid)
          if (!prof) {
            prof = { name: s.name !== '空槽' ? s.name : `设备${s.id}`, ssid, hasPass: false }
            profiles.push(prof)
          }
          foundCnt++
          return {
            ...s,
            ssid,
            name: prof.name,
            ssidVerified: true,
            wifiOnline: true,
            rssi: -35 - Math.floor(Math.random() * 14),
            batteryPct: s.batteryPct >= 0 ? s.batteryPct : 68 + Math.floor(Math.random() * 24),
            lastEvent: '初始化认槽完成',
          }
        })
        const msg = `初始化完成：已识别并保存 ${foundCnt} 台设备`
        setActiveJobMsg(msg)
        showToast(msg)
        return {
          ...prev,
          profiles,
          slots: nextSlots,
          logs: [`${new Date().toTimeString().slice(0, 8)}  ${msg}`, ...prev.logs].slice(0, 30),
        }
      })
    }, 750)
  }

  const handleWakeBySsid = async (raw: string) => {
    const target = raw.trim()
    if (!target) {
      showToast('请输入 Wi-Fi SSID 或场站名')
      return
    }
    if (isLive) {
      try {
        const j = await rackApi.wakeBySsid({ ssid: target, name: target, allowColdBoot: true })
        setActiveJobMsg(`任务 #${j.jobId} 已提交，正在定位 ${target}...`)
        if (j.jobId) void pollJob(j.jobId)
      } catch (e) {
        showToast(`调用失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setActiveJobMsg(`正在跨槽查找并唤醒 ${target}...`)
    window.setTimeout(() => {
      setStatus((prev) => {
        const prof = prev.profiles.find((p) => p.ssid === target || p.name === target)
        const realSsid = prof ? prof.ssid : target
        const match = prev.slots.find(
          (s) => s.present && (s.ssid === realSsid || SIM_HIDDEN_SSIDS[s.id] === realSsid),
        )
        if (!match) {
          const m = `未找到：在位槽位均未发现 ${realSsid}`
          setActiveJobMsg(m)
          showToast(m)
          return prev
        }
        const nextSlots = prev.slots.map((s) =>
          s.id === match.id
            ? {
                ...s,
                ssid: realSsid,
                name: prof ? prof.name : s.name,
                ssidVerified: true,
                wifiOnline: true,
                rssi: -39,
                lastEvent: '按需动态唤醒成功',
              }
            : s,
        )
        const m = `已上线：槽 ${match.id} (${prof?.name || match.name}) · ${realSsid}`
        setActiveJobMsg(m)
        showToast(m)
        return { ...prev, slots: nextSlots }
      })
    }, 650)
  }

  const handleChargeSlot = async (id: number) => {
    const target = status.slots[id - 1]
    if (!target || !target.present) return
    if (isLive) {
      try {
        const st = await rackApi.chargeSlot(id, !target.charging, status.onInsertMin)
        setStatus(st)
        showToast(target.charging ? `槽 ${id} 已停止充电` : `槽 ${id} 开启充电`)
      } catch (e) {
        showToast(`充电控制失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) =>
        s.id === id
          ? { ...s, charging: !s.charging, chargeMa: !s.charging ? 880 : 0 }
          : s,
      ),
    }))
    showToast(target.charging ? `${target.name} 已停止充电` : `${target.name} 开始充电`)
  }

  const handleBatterySlot = async (id: number) => {
    const target = status.slots[id - 1]
    if (!target || !target.present) return
    if (isLive) {
      try {
        const st = await rackApi.batterySlot(id)
        setStatus(st)
        showToast(`已请求槽 ${id} HiLink 电量`)
      } catch (e) {
        showToast(`读取电量失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    const pct = 45 + Math.floor(Math.random() * 50)
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) => (s.id === id ? { ...s, batteryPct: pct } : s)),
    }))
    showToast(`${target.name} 当前电量 ${pct}%`)
  }

  const handlePressSlot = async (id: number, mode: 'short' | 'long') => {
    const target = status.slots[id - 1]
    if (!target || !target.present) return
    if (isLive) {
      try {
        const st = await rackApi.pressSlot(id, mode)
        setStatus(st)
        showToast(`槽 ${id} ${mode === 'long' ? '长按 3.2s' : '短按'} 完成`)
      } catch (e) {
        showToast(`点动失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) =>
        s.id === id
          ? {
              ...s,
              wifiOnline: mode === 'long' ? !s.wifiOnline : true,
              lastEvent: mode === 'long' ? '手动长按' : '手动短按',
            }
          : s,
      ),
    }))
    showToast(`槽 ${id} ${mode === 'long' ? '长按 3.2s' : '短按'} 已执行`)
  }

  const handleCalibrateSlot = async (id: number, restDeg: number, pressDeg: number) => {
    if (isLive) {
      try {
        const st = await rackApi.calibrateSlot(id, restDeg, pressDeg, true)
        setStatus(st)
        showToast(`槽 ${id} 标定已保存并试按`)
      } catch (e) {
        showToast(`标定失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) => (s.id === id ? { ...s, restDeg, pressDeg } : s)),
    }))
    pushLocalLog(`槽 ${id} 标定保存 (${restDeg}° / ${pressDeg}°)`)
    showToast(`槽 ${id} 标定已保存并试按`)
  }

  const handleSelfTest = async () => {
    if (isLive) {
      try {
        const r = await rackApi.selfTest()
        setLastSelfTest(r)
        showToast(r.summary || '硬件自检完成')
        await refreshLive(false)
      } catch (e) {
        showToast(`自检失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    const r: SelfTestResult = {
      pca9685: true,
      ds3231: true,
      oled: true,
      ina1: true,
      ina2: true,
      mcp23017: true,
      busVolts: Number(status.busVolts).toFixed(2),
    }
    setLastSelfTest(r)
    pushLocalLog(`6 项硬件自检全部通过 · 5V=${r.busVolts}V`)
    showToast('6 项硬件自检全部通过')
  }

  const persistSchedules = async (next: ScheduleRule[], msg: string) => {
    setSchedules(next)
    if (isLive) {
      try {
        const st = await rackApi.saveSchedules(next)
        setStatus(st)
        showToast(msg)
      } catch (e) {
        showToast(`定时保存失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    pushLocalLog(msg)
    showToast(msg)
  }

  const persistProfiles = async (next: KnownProfile[], msg: string) => {
    if (isLive) {
      try {
        await rackApi.syncProfiles(next)
        await refreshLive(false)
        showToast(msg)
      } catch (e) {
        showToast(`档案保存失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setStatus((prev) => ({
      ...prev,
      profiles: next,
      slots: prev.slots.map((s) => {
        const m = next.find((p) => p.ssid === s.ssid)
        return m ? { ...s, name: m.name } : s
      }),
    }))
    pushLocalLog(msg)
    showToast(msg)
  }

  const handleSavePower = async (payload: {
    autoDiscoverOnInsert: boolean
    maxConcurrent: number
    onInsertMin: number
    chargeCutoffPct: number
    lowBattChargePct: number
  }) => {
    if (isLive) {
      try {
        const st = await rackApi.savePowerConfig(payload)
        setStatus(st)
        showToast('电源设置已保存')
      } catch (e) {
        showToast(`保存失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    setStatus((prev) => ({ ...prev, ...payload }))
    pushLocalLog('已保存电源与自动认槽设置')
    showToast('电源设置已保存')
  }

  const handleSaveWifi = async (ssid: string, pass: string) => {
    if (isLive) {
      try {
        await rackApi.saveWifi(ssid, pass)
        showToast(`已保存，工作台正在重启连接 ${ssid}`)
      } catch (e) {
        showToast(`配网失败：${e instanceof Error ? e.message : '异常'}`)
      }
      return
    }
    pushLocalLog(`已保存路由器 Wi-Fi: ${ssid} (仿真)`)
    showToast(`已保存局域网 Wi-Fi：${ssid}`)
  }

  const handleSaveConnection = (host: string, token: string) => {
    setStoredHost(host)
    setStoredToken(token)
    showToast('连接地址与口令已更新')
    void refreshLive(false)
  }

  const handleSimToggleWifi = (id: number) => {
    setStatus((prev) => ({
      ...prev,
      slots: prev.slots.map((s) => {
        if (s.id !== id) return s
        if (s.present) {
          return {
            ...s,
            present: false,
            charging: false,
            wifiOnline: false,
            chargeMa: 0,
            batteryPct: -1,
            ssid: '',
            name: '空槽',
            lastEvent: '已拔出',
          }
        }
        return { ...s, present: true, name: '待认槽', lastEvent: '磁吸落座' }
      }),
    }))
    showToast(`槽 ${id} 随身 Wi-Fi 状态已同步到 3D`)
  }

  const handleSimToggleUkey = (id: number) => {
    setUkeyPresent((prev) => prev.map((v, i) => (i === id - 1 ? !v : v)))
    showToast(`槽 ${id} UKey 状态已同步到 3D`)
  }

  const pageTitles: Record<MainTab, string> = {
    home: 'WifiRack',
    mine: '我的',
    profiles: '设备档案',
    debug: '工程调试',
  }

  const isSubPage = tab === 'debug' || tab === 'profiles'

  return (
    <KonstaApp theme="ios" safeAreas>
      <div className="mobile-shell">
        <Page className="!min-h-[100svh] !bg-[#f2f4f7]">
          {/* 顶部毛玻璃导航栏 */}
          <header className="sticky top-0 z-30 flex items-center justify-between gap-2 bg-[#f2f4f7]/88 px-4 pt-[calc(10px+env(safe-area-inset-top,0px))] pb-2.5 backdrop-blur-xl">
            <div className="flex min-w-0 items-center gap-2">
              {isSubPage && (
                <button
                  type="button"
                  onClick={() => {
                    setTab('mine')
                    window.scrollTo(0, 0)
                  }}
                  aria-label="返回"
                  className="flex h-8.5 w-8.5 shrink-0 items-center justify-center rounded-full border border-slate-900/8 bg-white text-slate-800 active:scale-90 transition-transform"
                >
                  <ArrowLeft className="h-4 w-4" />
                </button>
              )}
              <h1 className="m-0 truncate text-[20px] font-bold tracking-tight text-slate-900">
                {pageTitles[tab]}
              </h1>
              <span className="num inline-flex shrink-0 items-center gap-1.5 rounded-full border border-slate-900/8 bg-white px-2.5 py-0.5 text-[11px] font-semibold text-slate-600">
                <i
                  className={`h-1.5 w-1.5 rounded-full ${
                    isLive
                      ? 'bg-emerald-500 shadow-[0_0_0_3px_rgba(16,185,129,0.22)]'
                      : 'bg-amber-500 shadow-[0_0_0_3px_rgba(245,158,11,0.22)]'
                  } ${status.busy ? 'animate-pulse' : ''}`}
                />
                {isLive ? `实机 v${status.version}` : '仿真'} · {status.time.slice(0, 5)}
              </span>
            </div>
            <button
              type="button"
              onClick={handleScan}
              aria-label="刷新"
              className="flex h-9 w-9 shrink-0 items-center justify-center rounded-full border border-slate-900/8 bg-white text-slate-700 shadow-xs active:scale-90 transition-transform"
            >
              <RefreshCw className={`h-4 w-4 ${scanning ? 'animate-spin' : ''}`} />
            </button>
          </header>

          {/* 主视图 */}
          {tab === 'home' && (
            <HomeView
              status={status}
              ukeyPresent={ukeyPresent}
              selectedSlot={selectedSlot}
              schedules={schedules}
              onSelectSlot={(id) => {
                setSelectedSlot(id)
                setSheet({ type: 'slot', id })
              }}
              onWakeSlot={(id) => void handleWakeSlot(id)}
              onWakeAll={() => void handleWakeAll()}
              onAddSchedule={() => setSheet({ type: 'sched', index: -1 })}
              onToggleSchedule={(idx, en) => {
                const next = schedules.map((r, i) => (i === idx ? { ...r, en } : r))
                void persistSchedules(
                  next,
                  en ? `已启用 ${next[idx].time} 定时` : `已关闭 ${next[idx].time} 定时`,
                )
              }}
              onEditSchedule={(idx) => setSheet({ type: 'sched', index: idx })}
            />
          )}

          {tab === 'mine' && (
            <MineView
              status={status}
              onOpenProfiles={() => {
                setTab('profiles')
                window.scrollTo(0, 0)
              }}
              onOpenPower={() => setSheet({ type: 'power' })}
              onOpenNet={() => setSheet({ type: 'net' })}
              onEnterDebug={() => {
                setTab('debug')
                window.scrollTo(0, 0)
              }}
            />
          )}

          {tab === 'profiles' && (
            <ProfilesView
              status={status}
              onInitDiscover={() => void handleDiscoverAll()}
              onAddProfile={() => setSheet({ type: 'profile', index: -1 })}
              onEditProfile={(index) => setSheet({ type: 'profile', index })}
            />
          )}

          {tab === 'debug' && (
            <DebugView
              status={status}
              isLive={isLive}
              ukeyPresent={ukeyPresent}
              activeJobMsg={activeJobMsg}
              lastSelfTest={lastSelfTest}
              onClearJob={() => setActiveJobMsg('')}
              onWakeBySsid={(s) => void handleWakeBySsid(s)}
              onDiscoverAll={() => void handleDiscoverAll()}
              onScan={() => void handleScan()}
              onPressSlot={(id, mode) => void handlePressSlot(id, mode)}
              onChargeSlot={(id) => void handleChargeSlot(id)}
              onBatterySlot={(id) => void handleBatterySlot(id)}
              onCalibrateSlot={(id, r, p) => void handleCalibrateSlot(id, r, p)}
              onSelfTest={() => void handleSelfTest()}
              onSimToggleWifi={handleSimToggleWifi}
              onSimToggleUkey={handleSimToggleUkey}
            />
          )}

          {/* Konsta iOS 极简双 Tab 底栏（首页 / 我的；进入二级页时自动收起） */}
          {!isSubPage && (
            <Tabbar
              labels
              icons
              className="!fixed !bottom-0 !left-1/2 !z-40 !w-full !max-w-[430px] !-translate-x-1/2 !border-t !border-slate-900/8 !bg-white/88 !backdrop-blur-xl"
            >
              <TabbarLink
                active={tab === 'home'}
                onClick={() => {
                  setTab('home')
                  window.scrollTo(0, 0)
                }}
                icon={<Home className="h-5 w-5" />}
                label="首页"
              />
              <TabbarLink
                active={tab === 'mine'}
                onClick={() => {
                  setTab('mine')
                  window.scrollTo(0, 0)
                }}
                icon={<Settings className="h-5 w-5" />}
                label="我的"
              />
            </Tabbar>
          )}

          {/* 全部底部抽屉 */}
          <AppSheets
            sheet={sheet}
            status={status}
            ukeyPresent={ukeyPresent}
            schedules={schedules}
            scanning={scanning}
            onScanNearby={() => void handleScan()}
            onClose={() => setSheet(null)}
            onWakeSlot={(id) => void handleWakeSlot(id)}
            onChargeSlot={(id) => void handleChargeSlot(id)}
            onBatterySlot={(id) => void handleBatterySlot(id)}
            onSaveSchedule={(index, rule) => {
              const next =
                index < 0
                  ? [...schedules, rule]
                  : schedules.map((r, i) => (i === index ? rule : r))
              void persistSchedules(next, index < 0 ? `已新建 ${rule.time} 定时` : `已更新 ${rule.time} 定时`)
            }}
            onDeleteSchedule={(index) => {
              const next = schedules.filter((_, i) => i !== index)
              void persistSchedules(next, '已删除定时计划')
            }}
            onSaveProfile={(index, profile) => {
              const next =
                index < 0
                  ? [...status.profiles, profile]
                  : status.profiles.map((p, i) => (i === index ? profile : p))
              void persistProfiles(next, index < 0 ? `已新增 ${profile.name}` : `已更新 ${profile.name}`)
            }}
            onDeleteProfile={(index) => {
              const next = status.profiles.filter((_, i) => i !== index)
              void persistProfiles(next, '已删除设备档案')
            }}
            onSavePower={(payload) => void handleSavePower(payload)}
            onSaveWifi={(ssid, pass) => void handleSaveWifi(ssid, pass)}
            onSaveConnection={handleSaveConnection}
          />

          {/* 顶部灵动轻提示胶囊（单行居中，绝不遮挡底部 Tabbar 或 Sheet 操作按钮） */}
          <div
            aria-live="polite"
            className={`pointer-events-none fixed top-[14px] left-1/2 z-[120] w-max max-w-[min(360px,calc(100vw-28px))] -translate-x-1/2 truncate rounded-full bg-[#182026]/92 px-4 py-2 text-center text-[12px] font-semibold text-white shadow-[0_8px_24px_rgba(15,23,42,0.22)] backdrop-blur-md transition-all duration-200 ${
              toastOpen
                ? 'translate-y-0 scale-100 opacity-100'
                : '-translate-y-3 scale-95 opacity-0'
            }`}
          >
            {toastMsg}
          </div>
        </Page>
      </div>
    </KonstaApp>
  )
}
