import { List, ListItem } from 'konsta/react'
import { ChevronRight, Cpu, Globe, ShieldCheck, Wrench } from 'lucide-react'
import type { RackStatus } from '../types'

interface Props {
  status: RackStatus
  onOpenProfiles: () => void
  onOpenPower: () => void
  onOpenNet: () => void
  onEnterDebug: () => void
}

export default function MineView({
  status,
  onOpenProfiles,
  onOpenPower,
  onOpenNet,
  onEnterDebug,
}: Props) {
  const count = status.profiles.length

  return (
    <div className="space-y-4 px-3.5 pt-2 pb-28">
      {/* 1. 设备管理：进入「设备档案」（空档案时自动提示首次初始化，有档案时支持增删改查） */}
      <div>
        <div className="mb-1.5 px-1 text-[12.5px] font-bold text-slate-500">设备管理</div>
        <List strong inset className="!m-0 !rounded-[18px] shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
          <ListItem
            link
            title={<span className="text-[15px] font-semibold text-slate-900">设备档案</span>}
            after={
              <span
                className={`text-[13px] font-semibold ${
                  count > 0 ? 'text-slate-400' : 'text-[#0f6cbd]'
                }`}
              >
                {count > 0 ? `${count} 台` : '去初始化'}
              </span>
            }
            media={
              <span className="flex h-8 w-8 items-center justify-center rounded-lg bg-[#e6f2fc] text-[#0f6cbd]">
                <Cpu className="h-4 w-4" />
              </span>
            }
            onClick={onOpenProfiles}
          />
        </List>
      </div>

      {/* 2. 工作台设置（仅主标题，极简克制） */}
      <div>
        <div className="mb-1.5 px-1 text-[12.5px] font-bold text-slate-500">工作台设置</div>
        <List strong inset className="!m-0 !rounded-[18px] shadow-[0_2px_10px_rgba(15,23,42,0.04)]">
          <ListItem
            link
            title={<span className="text-[15px] font-semibold text-slate-900">电源保护与自动充电</span>}
            media={
              <span className="flex h-8 w-8 items-center justify-center rounded-lg bg-emerald-50 text-emerald-600">
                <ShieldCheck className="h-4 w-4" />
              </span>
            }
            onClick={onOpenPower}
          />
          <ListItem
            link
            title={<span className="text-[15px] font-semibold text-slate-900">Wi-Fi 访问与配网口令</span>}
            media={
              <span className="flex h-8 w-8 items-center justify-center rounded-lg bg-sky-50 text-sky-600">
                <Globe className="h-4 w-4" />
              </span>
            }
            onClick={onOpenNet}
          />
        </List>
      </div>

      {/* 3. 深层隐藏入口：工程与硬件调试 */}
      <div className="pt-4 text-center">
        <button
          type="button"
          onClick={onEnterDebug}
          className="inline-flex items-center gap-1.5 rounded-full px-4 py-2 text-[12px] font-semibold text-slate-400 active:bg-slate-900/5 active:text-slate-600"
        >
          <Wrench className="h-3.5 w-3.5" />
          <span>工程与硬件调试（装机 / 维护专用）</span>
          <ChevronRight className="h-3.5 w-3.5" />
        </button>
      </div>
    </div>
  )
}
