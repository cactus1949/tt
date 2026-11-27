import { useState } from 'react'
import { ChevronRight, Plus, Radar, Search } from 'lucide-react'
import type { RackStatus } from '../types'

interface Props {
  status: RackStatus
  onInitDiscover: () => void
  onAddProfile: () => void
  onEditProfile: (index: number) => void
}

export default function ProfilesView({
  status,
  onInitDiscover,
  onAddProfile,
  onEditProfile,
}: Props) {
  const [query, setQuery] = useState('')
  const isEmpty = status.profiles.length === 0
  const q = query.trim().toLowerCase()
  const filtered = status.profiles
    .map((p, idx) => ({ ...p, idx }))
    .filter((p) => !q || p.name.toLowerCase().includes(q) || p.ssid.toLowerCase().includes(q))

  return (
    <div className="space-y-3.5 px-3.5 pt-2 pb-16">
      {isEmpty ? (
        <section className="rounded-[24px] border border-slate-900/8 bg-white px-5 py-8 text-center shadow-[0_6px_24px_rgba(15,23,42,0.05)]">
          <div className="mx-auto mb-3.5 flex h-14 w-14 items-center justify-center rounded-2xl bg-[#e6f2fc] text-[#0f6cbd]">
            <Radar className="h-7 w-7" strokeWidth={2} />
          </div>
          <h2 className="m-0 text-[17px] font-bold text-slate-900">初始化设备档案</h2>
          <p className="mx-auto mt-1.5 text-[13px] text-slate-500">
            插入全部随身 Wi-Fi 后，点击一键识别
          </p>
          <div className="mt-5 space-y-2.5">
            <button
              type="button"
              onClick={onInitDiscover}
              className="inline-flex h-11.5 w-full items-center justify-center gap-2 rounded-2xl bg-[#0f6cbd] text-[14px] font-bold text-white shadow-[0_8px_20px_rgba(15,108,189,0.25)] active:scale-[0.98] transition-transform"
            >
              <Radar className="h-4 w-4" />
              <span>一键识别全部设备</span>
            </button>
            <button
              type="button"
              onClick={onAddProfile}
              className="inline-flex h-11 w-full items-center justify-center gap-1.5 rounded-2xl border border-slate-900/12 bg-slate-50 text-[13.5px] font-semibold text-slate-700 active:scale-[0.98] transition-transform"
            >
              <Plus className="h-4 w-4" />
              <span>手动新增</span>
            </button>
          </div>
        </section>
      ) : (
        <>
          <div className="flex items-center gap-2">
            <div className="relative flex-1">
              <Search className="pointer-events-none absolute top-1/2 left-3 h-4 w-4 -translate-y-1/2 text-slate-400" />
              <input
                type="text"
                value={query}
                onChange={(e) => setQuery(e.target.value)}
                placeholder="搜索场站或 SSID"
                className="h-10 w-full rounded-xl border border-slate-900/10 bg-white pr-3 pl-9 text-[13.5px] text-slate-800 shadow-[0_1px_4px_rgba(15,23,42,0.03)] outline-none focus:border-[#0f6cbd]"
              />
            </div>
            <button
              type="button"
              onClick={onAddProfile}
              className="inline-flex h-10 shrink-0 items-center gap-1 rounded-xl bg-[#182026] px-3.5 text-[13px] font-bold text-white shadow-xs active:scale-95 transition-transform"
            >
              <Plus className="h-4 w-4" strokeWidth={2.5} />
              <span>新增</span>
            </button>
          </div>

          <section className="overflow-hidden rounded-[20px] border border-slate-900/8 bg-white shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
            <div className="divide-y divide-slate-900/6">
              {filtered.length > 0 ? (
                filtered.map((p) => (
                  <button
                    key={`${p.ssid}_${p.idx}`}
                    type="button"
                    onClick={() => onEditProfile(p.idx)}
                    className="flex w-full items-center justify-between gap-2 px-4 py-3 text-left active:bg-slate-50"
                  >
                    <div className="min-w-0">
                      <div className="truncate text-[15px] font-bold text-slate-900">{p.name}</div>
                      <div className="num mt-0.5 truncate text-[12px] text-slate-500">{p.ssid}</div>
                    </div>
                    <ChevronRight className="h-4 w-4 shrink-0 text-slate-400" />
                  </button>
                ))
              ) : (
                <div className="py-8 text-center text-[13px] text-slate-400">暂无匹配设备</div>
              )}
            </div>
          </section>

          <button
            type="button"
            onClick={onInitDiscover}
            className="inline-flex h-11 w-full items-center justify-center gap-1.5 rounded-2xl border border-[#0f6cbd]/20 bg-[#e6f2fc] text-[13.5px] font-bold text-[#0f6cbd] active:scale-[0.98] transition-transform"
          >
            <Radar className="h-4 w-4" />
            <span>重新识别设备</span>
          </button>
        </>
      )}
    </div>
  )
}
