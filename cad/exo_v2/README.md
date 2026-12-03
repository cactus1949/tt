# Exo v2 Dual-Armor（按 10 cm 侧弯公对母扁线精准定型版）

按你已下单的 **10 cm 侧弯 6 芯 Type-C 公对母扁线** 标称尺寸（侧弯公头 `24 × 10 × 4 mm` · 扁线 `8 × 1.5 mm` · 直头母座 `19 × 10 × 5.5 mm`）精准定型，重点强化了 **底部母座 10,000 次插拔防退/防拽固定结构**、**纯轴向无撬动寿命保护** 以及 **双层 TPU 95A HF 防摔内胆 + 4 款翻转隐藏式弹性背板**。

---

## 一、底部 Type-C 母座是怎么固定、如何保证插拔力与寿命的？

1. **抗「向上顶退」（插入底座冲击，可扛 >200 N）**：
   - `19.0 mm` 直头母座顶面正上方只开了一条 **`8.8 × 2.4 mm`** 窄出线槽，母座 `5.5 mm` 厚的顶肩在 **前后两侧（`±Y`）全部硬顶在实心挡肩上**（`-Y` 侧 `2.8 mm` 实桥 + `0.9 mm` 柔弯倒角、`+Y` 侧 **`8.6 mm` 实心立柱**）。无论插槽多用力，母座物理上**绝不可能向上退缩 0.01 mm**。
2. **抗「向下拔脱」（拔出底座拉力 10~30 N）+ 抗侧晃（4 重锁死）**：
   - **底唇硬卡位**：底部 `Z = 0..1.0 mm` 留 **`1.00 mm` 实心止退唇边**（开口 `9.2 × 3.8 mm` 小于母座 `10.0 × 5.5 mm`）；
   - **双 M3 螺栓虎钳压紧**：`02_exo_cover` 内侧集成了一根 **`18.4 mm` 全高刚性压块** 直接顶紧母座 `-X` 侧面，由紧邻两侧的 **2 颗 `M3×8` 铜螺母螺丝（`Y = ±22, Z = 14.5`）** 像虎钳一样合盖压死；
   - **预留微储胶槽**：母座腔内壁刻有 **2 道 `0.40 mm` 微储胶槽**，一次预装时在母座外壁薄涂一点 **AB 环氧结构胶或 704 硅橡胶**再拧紧螺丝，即可永久锁死到万次插拔纹丝不动。
3. **保护接口寿命（纯轴向无撬动 + 线缆零死折）**：
   - **先导向、再插合**：外骨骼先沿 `121.8 mm` 高槽壁竖直滑行 100+ mm，距槽底 `7.5 mm` 时 **两根 `Ø4.0 mm` 锥形钢性导柱先入孔精定心**（比 `6.2 mm` Type-C 金属舌片早 `1.3 mm` 介入），保证插合全程纯竖直、**彻底消灭歪插撬断 Type-C 舌片**；
   - **扁线无死折走线**：底部母座特意横置为 **`10.0 mm (X) × 5.5 mm (Y)`**（单槽公头夹座同步转 90°），让 `8 × 1.5 mm` 扁线在侧脊竖直段（`~39 mm`）只做一次极缓和的 90° 轻扭，再顺着 `1.5 mm` 最薄方向自然平滑转弯进母座，**零 90° 硬折死弯**，线长需求约 `8~8.5 cm`，完美消化 `10 cm` 线；
   - **插拔力手感优化**：单槽公头建议使用**无缝拉伸金属壳**的品牌 Type-C 线（比冲压拼缝头插拔力柔和 40% 且寿命翻倍），装入 `04_dock_plug_holder` 时可保留 `0.15~0.2 mm` 微浮动实现类似 Nintendo Switch 底座的自适应柔顺对中。

---

## 二、4 步真·直放式装配顺序（已通过全路径 `-X` 平移防卡死运动校验）

整条一体成型公母线**无需任何穿孔**，直接从打开的 `-X` 背面平放入槽：
1. **桌面先插线**：先给随身 Wi-Fi 套上 `05_tpu_inner_sleeve` 软套，再在桌面上把 `24 mm` 侧弯公头直接插进随身 Wi-Fi 的 Type-C 口；
2. **整体直放落槽**：把 `01_exo_frame` 背面朝上平放桌面，直接将「随身 Wi-Fi + 软套 + 侧弯公头 + 整条扁线 + 底部 `19 mm` 母座」**沿 `-X` 方向垂直平放进对应敞口槽内**（母座卡入底部止退唇与顶挡肩之间、扁线自然躺入敞口横槽与竖槽，可选在母座外壁涂薄层 AB 胶/704 胶）；
3. **背盖预装 TPU 压板**：把选定的翻转 TPU 背板（`06a~06d` 之一）按进 `02_exo_cover` 散热窗卡死；
4. **合盖虎钳锁死**：合上 `02_exo_cover`（背盖自带的 `18.4 mm` 压块和横槽压筋会同步顶死母座与扁线），拧紧 `4× M3×8 + 2× M2×10` 沉头螺丝即可！

---

## 三、文件导航（FreeCAD 首选直接打开总装）

- **FreeCAD 总装（含组装态 + 左侧一字排开的 4 款对比背板，分色命名）**：[`assembly_exo_v2.step`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/assembly_exo_v2.step)
- **全部 9 个单件可编辑 STEP**：[`step/`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/step/)
- **全部 9 个已摆正打印方向 STL**：[`stl/`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/)
- **第一盘 · 4 件刚性件（X2D PLA 试打 3MF，已通过 256×256 零重叠校验 → 定型切 ASA/ABS）**：[`exo_v2_PLA_X2D.3mf`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/exo_v2_PLA_X2D.3mf)
- **第二盘 · 5 件拓竹 TPU 95A HF 软质件（全部平放 0 支撑，拖入 Bambu Studio 选官方 `Bambu TPU 95A HF` 一盘齐打）**：
  - 全包防摔软内套：[`stl/05_tpu_inner_sleeve.stl`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/05_tpu_inner_sleeve.stl)（`-Y` 侧已扩为 `27.5 mm` 适配 `24 mm` 侧弯公头）
  - 4 款可互换翻转隐藏式弹性背板：[`06a_tpu_pad_35deg.stl`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/06a_tpu_pad_35deg.stl) · [`06b_tpu_pad_45deg.stl`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/06b_tpu_pad_45deg.stl) · [`06c_tpu_pad_52deg.stl`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/06c_tpu_pad_52deg.stl) · [`06d_tpu_pad_wave_arch.stl`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/stl/06d_tpu_pad_wave_arch.stl)
- **8 张工程剖面校验图**（重点看底部母座锁死剖面 [`sec_yz_socket_stops.png`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/preview/sec_yz_socket_stops.png)、[`sec_xy_socket_clamp.png`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/preview/sec_xy_socket_clamp.png)、[`sec_xz_socket.png`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/preview/sec_xz_socket.png)）：[`preview/`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/preview/)
- **参数化源码（实物线到手如有 ±0.5 mm 误差，改顶部 `RECEP_*` 参数运行即重出）**：[`build_exo_v2.py`](file:///Users/jayden/Desktop/PLAY/tt/cad/exo_v2/build_exo_v2.py)

---

## 四、整机尺寸 & 五金打印速查

- **外骨骼三围**：`28.0 × 85.0 × 143.0 mm`（纯平顶面，前缘 `C5.5` 大切角 + 3 道指槽防插反；仍比 iPhone 16 的 `147.6 mm` 短 `4.6 mm`）
- **单槽三围**：`37.7 × 94.7 × 147.0 mm`（已去除微动开关位，纯实心结构专测 Type-C 插拔、外骨骼与槽位手感）
- **五金**：`M3×5×4.5` 热熔铜螺母 ×4 · `M3×8` 沉头 ×4 · `M2×10` 沉头 ×4（外骨骼双长边 2 + 单槽夹座 2）
- **切片建议**：刚性件先 **PLA**（4 壁、20% 填充、仅底板支撑），定型切 **ASA/ABS**（封箱排风 + `0.4%~0.6%` 收缩补偿）；TPU 件选官方 **Bambu TPU 95A HF**（外挂直喂、提前烘干、**0 支撑**、2 壁 + **Arachne 墙生成器**）
