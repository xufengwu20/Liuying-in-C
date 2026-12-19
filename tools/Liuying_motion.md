# 流萤通用烘焙播放、附件与动作接入

## 单包运行时播放器

在仓库根目录使用已编译的原生主程序。此包不依赖 VMD，也不需要知更鸟的 IK、弹簧数组或待机配置。

```powershell
conda activate model_cpp
.\build\robin_live.exe --pack web\assets\liuying_runtime\Liuying.pack --size 1280x720 --quality auto
```

| 按键 | 动作 |
|---|---|
| 1、2 | 分别切换剑和变身器。可同时显示或全部隐藏 |
| 3 | 切换可见附件的手指锁定 |
| 左、右 | 立即切换片段并从头开始 |
| Enter 或 G | 从头重播所选片段 |
| Space 或 P | 暂停和继续。单帧保持，非循环片段结束后按 Enter 重播 |
| F1 至 F4、Home | 切换和重置视角 |

同一次加载的渲染结果见 [剑](../web/assets/liuying_runtime/sword.png)、[双持](../web/assets/liuying_runtime/both.png)、[变身器](../web/assets/liuying_runtime/device.png)、[空手](../web/assets/liuying_runtime/empty.png)。运行只需要 liuying_runtime 目录内的 pack、look.side、textures。下方旧版 fixed 目录是离线导出输入和静态回归样本。

### 离线重建

```powershell
& "$HOME/.conda/envs/py_tools/python.exe" -B tools/build_baked_demo.py
conda activate model_cpp
ninja -C build robin_live
```

生成器以 liuying 空手包为基底，读取两个 fixed 包的独立网格、握持参数和切线。两个道具共用一张 prop.rtex。重建会更新 liuying_runtime 中的生成文件，保留输入。脚本只依赖 Python 标准库。

| 合成片段 | 帧数及速率 | 验证内容 |
|---|---|---|
| Grip_Test | 90 帧，30 fps，循环 | 手腕旋转、头部局部位置与缩放、眨眼、根位移、右食指冲突轨 |
| Single_Frame | 1 帧，30 fps | 全部常量，n_dense 为 0，持续保持并可切换道具 |
| Once_Test | 2 帧，1 fps | 四元数终点故意取反号，验证短弧插值和末帧保持 |

### 播放选择和采样

1. 如果 clips 段为空，使用静态姿态。保留空段目录项。
2. 在 settings 中写入一行 `playback.mode = "baked"` 可以直接使用烘焙模式。生成器已写入该行。否则沿用已有 Idle 与完整控制器的初始化。缺少 Idle 或 IK、spring 初始化失败时，有片段就走烘焙模式。显式内存错误仍会报错。
3. 通过 live_app_play_clip 选择片段。通用采样沿用 motion.c 的 end 规则，正数时裁剪至有效末帧，0 采用 n_frames−1。每秒推进 fps 帧，缺省 30。循环周期为末帧索引加一，最后一帧插回首帧。非循环到末帧停止。渲染器仍要求配套相机、主光源、头部骨骼和 look.side。
4. body_sample 分别读取相邻整帧，位置、缩放和形态键线性插值。四元数先归一化，点积为负时翻转后一个，再线性混合并归一化。每帧重新取样，不在上一帧上累加手型。默认原地播放；需要保留最后三个通道的骨架根平移时加 --root-motion。
5. 依次应用握持层、body_pose、live_place、body_attach_world。普通网格走 body_skin_mesh，附件单独变换。静态和暂停状态切换道具时也会重算当前帧。完整 Robin 控制器不经过此分支。

### AccessoryInstance 与运行时装配

在 arrays 和 array_data 中追加以下可选 BodyArray，数据偏移按 16 字节对齐。

| 数组 | 类型与形状 | 含义 |
|---|---|---|
| accessories | int32[N,3] | 每行依次为独立 mesh 索引、子 attach 索引、初始 visible |
| prop_xyz_i | float32[该网格点数,3] | 第 i 个实例的物体空间点，已逆变换移除静止装配 |
| grip_i | float32[骨骼数,4] | 可选。单位 WXYZ 行覆盖对应关节，零行保持动画 |

索引 i 从 0 开始。剑对应 Sword → Grip.R，变身器对应 Device → Grip.L。子节点必须是 BODY_PARENT_ATTACH。实例启动时复制子节点 local 和父挂点索引，之后以实例状态为准。每个实例独占一个网格，当前可见性掩码支持 mesh 索引 0 到 31。可按以下方式修改实例，不必写回 pack。

```c
int grip = body_find_attach(app.pk, "Grip.R");
live_app_set_accessory(&app, 0, grip, NULL, 1, 1);
```

后四个参数是挂点索引、列主序 local[16]（NULL 沿用当前值）、visible 和 lock_fingers。换手时需重新拟合局部矩阵和对应侧手型，接口不会自动镜像。每帧使用 inverse(arm_world) × fr.attach[挂点] × local × prop_xyz。握点已补偿腕骨尾端，无需重复平移。附件跳过原始腕骨蒙皮。隐藏时过滤阴影、实体、描边和透明绘制，保留固定构图。当前是刚性附件，未实现羽翼单独动画。

### VMD 输出约定与手型优先级

- 按下方 VMD 接入顺序在 Blender 中求值。把相同骨骼顺序的每帧 8049 个标量输入 build_baked_demo.py 内的 clip(label, frames, fps, loop)。每列完全相同则去重写入 clip_const，其余列按帧写 clip_dense。当前生成器只提供测试帧，没有直接读取 VMD。
- 需要强制抓握时保持开关 3 打开。仅在附件可见时覆盖该侧 15 根手指骨的旋转。手腕和前臂由动画驱动，腕骨姿态决定挂点。持剑时禁止把旧版静态腕角再乘到 VMD 上。
- 完整握持动作可关闭锁定，让动画接管手指。若只想补缺失轨道，离线读取 VMD 的原始轨道名，将已有轨道对应的 grip_i 行清零，只保留缺失手指的非零行。不要仅凭 clip_kmask 判断源轨是否存在，常量轨和缺失轨可能重合。
- 隐藏附件立即恢复原始手指轨。当前为开关式切换，没有自动抓放事件或渐变层。以后做拔剑动作时可按时间点调用实例接口，必要时增加姿态混合。

## 固定手型旧包与回归测试

```powershell
conda activate model_cpp
ninja -C build robin_live
.\build\robin_live.exe --pack web\assets\liuying_grip_fixed\Liuying.pack --size 1280x720 --quality auto
```

将目录换为 liuying_device_fixed 预览左手变身器，换为 liuying 预览空手。知更鸟使用 web\assets\textures_rtex\robin.pack。
静态模式仍要求有效的网格、look.side、Bip001 Head、ZZZ_Camera、ZZZ_KeyLight。缺动画时保留空段目录项。按 F1 至 F4 切换视角，Home、R 或 0 复位，Esc 退出。F5 至 F8 由 SDL 主程序处理。动作专用快捷键在静态模式下忽略。

```powershell
$files = (Get-ChildItem core/*.c).FullName
& "$HOME/.conda/envs/model_cpp/Library/mingw-w64/bin/cc.exe" -O2 -std=c11 -Icore tools/test_live_modes.c $files -o build/test_live_modes.exe -lm
.\build\test_live_modes.exe
```

不加 -DNDEBUG，测试使用 assert。测试分别屏蔽 settings、point_part、spring_bone，再用完整知更鸟数据播放一次动作。两个附件各旋转手腕 0.7 弧度，逐点比较旋转前后 Grip 局部坐标。

## 重新生成两个独立附件包

```powershell
& D:\tool\blender.exe -b --factory-startup web/assets/liuying/accessories.blend --python-exit-code 1 -P tools/liuying_grip.py
& D:\tool\blender.exe -b --factory-startup web/assets/liuying/accessories.blend --python-exit-code 1 -P tools/liuying_grip.py -- --device
& "$HOME/.conda/envs/py_tools/python.exe" -B tools/grip_textures.py
```

### 静态握持与挂点

使用新版 robin_live.exe。空手包 liuying/Liuying.pack 保持张手。两个 fixed 目录各自包含独立网格、贴图、look.side、grip.json 和全身及近景截图。重新导出后需重新运行 grip_textures.py。手型和腕角为静态拟合值，未使用 VMD。

在 Blender 中从腕关节到中指根构建掌长方向 D，用小指根到食指根的向量正交化得到 A，掌心法向 P 由叉积与左右手符号确定。剑柄取 Z 为 0.145 和 0.215 的两个窄截面。变身器只取本体材质，排除羽翼，取 0.202 和 0.264 两截面。截面窗口为 ±0.006，中心用 XY 包围盒中点。两中心连线定义纵轴，原模型 +Y 定义面向参考。剑刃和变身器分别用独立的朝向和掌心偏移，参数在 liuying_grip.py 中。

body_attach_world() 以骨尾为基准。现有 Grip 局部平移为 (0, -腕骨长度, 0)，与骨尾平移相消，子节点不得再次减骨长。令 G 为补偿后的静止 Grip 骨架空间矩阵，T 为目标握点，C 为原握柄中点，R 为朝向基变换，S 为统一缩放。子节点 local = inverse(G) × Translate(T) × R × S × Translate(-C)。矩阵含缩放，以下按 C 列主序每行一列列出。导出顶点使用 G × local × object_world，分裂法线用逆转置归一化，切线用变换后的表面和 UV 重建。旧渲染器依靠单腕骨 100% 权重跟随，不能再乘一次子节点矩阵。

#### Sword · Grip.R · 腕骨索引 192

握持中点 [-0.0, -0.000125, 0.18]。完整精度及局部四元数见 [grip.json](../web/assets/liuying_grip_fixed/grip.json)。

```c
float local[16] = {
    0.179953039f, 0.428517282f, 0.905389547f, 0.000000000f,
    -0.036164936f, 0.922063231f, -0.429221183f, 0.000000000f,
    -1.001024365f, 0.043721467f, 0.178267807f, 0.000000000f,
    0.170691013f, 0.061137635f, -0.059523929f, 1.000000000f,
};
```

| 骨骼 | 局部旋转角（度） |
|---|---:|
| 人指１.R | 62.0 |
| 人指２.R | 79.0 |
| 人指３.R | 47.0 |
| 中指１.R | 70.0 |
| 中指２.R | 77.0 |
| 中指３.R | 42.0 |
| 薬指１.R | 65.0 |
| 薬指２.R | 78.0 |
| 薬指３.R | 45.0 |
| 小指１.R | 54.0 |
| 小指２.R | 73.0 |
| 小指３.R | 39.0 |
| 親指０.R | 31.29 |
| 親指１.R | 53.13 |
| 親指２.R | 24.16 |
| 手首.R | 33.52 |

#### Device · Grip.L · 腕骨索引 334

握持中点 [-0.0, 0.003998, 0.233]。完整精度及局部四元数见 [grip.json](../web/assets/liuying_device_fixed/grip.json)。

```c
float local[16] = {
    0.178249255f, 1.001972079f, -0.004437421f, 0.000000000f,
    0.205179319f, -0.040912077f, -0.995976329f, 0.000000000f,
    -0.980749547f, 0.173547328f, -0.209171265f, 0.000000000f,
    0.255553812f, 0.034153558f, 0.120972283f, 1.000000000f,
};
```

| 骨骼 | 局部旋转角（度） |
|---|---:|
| 人指１.L | 18.0 |
| 人指２.L | 40.0 |
| 人指３.L | 30.0 |
| 中指１.L | 10.0 |
| 中指２.L | 40.0 |
| 中指３.L | 34.0 |
| 薬指１.L | 10.0 |
| 薬指２.L | 39.0 |
| 薬指３.L | 31.0 |
| 小指１.L | 18.0 |
| 小指２.L | 39.0 |
| 小指３.L | 32.0 |
| 親指０.L | 54.56 |
| 親指１.L | 52.61 |
| 親指２.L | 36.57 |

四指绕 D × P 弯曲。拇指按三段目标方向依次对掌，表内是每关节的局部轴角幅值。右腕先绕 D 转 −17° 再绕 P 转 29°，表中为合成角。左腕保持原姿态。两个包都保持 clips=0，arrays 中 static_pose_wxyz 为 [骨骼数,4] 的 float32，零行表示不覆盖。只在 live_app 静态分支和静态预览中应用。原始 bones、身体权重、形态键与 Grip 不变。

### 用 VMD 替换握持

1. 导入带握持的 VMD，在 Blender 求值手腕和各指关节，按下文方式烘焙到 clip。使用原始 rest 与原始权重。不要把静态角度加到动画上。
2. 完整动画优先移除 static_pose_wxyz，或直接跳过 apply_static_pose。若 VMD 缺手指轨，按缺失轨逐项填入 grip.json 中局部 wxyz，仅补手指，手腕服从动作。当前静态分支不负责播放 VMD。
3. 新版使用顶部描述的独立实例。旧版 fixed 包仍使用单骨绑定。逐帧检查握柄、指尖和翼片。

## 骨骼清单

```powershell
& D:\tool\blender.exe -b --factory-startup --addons bl_ext.blender_org.mmd_tools --python-exit-code 1 -P tools/audit_liuying.py
```

结果见 [798 根逐骨清单](../web/assets/liuying/bones_798.csv)。PMX 索引、日文名、可控标记、刚体模式来自源 PMX。父索引和影响点数来自 pack。分类综合名称、附加变换和刚体关联，是导入建议。未取得 VMD，无法确认哪些轨道实际有关键帧。

| 类别 | 数量 | 有直接权重 | 接入策略 |
|---|---:|---:|---|
| 主运动、手指、眼睛 | 53 | 45 | 优先匹配源轨道 |
| 根与 IK 等控制 | 12 | 0 | 在 Blender 解算，保留父链效果 |
| 联动、扭转与辅助 | 36 | 24 | 烘焙约束结果，避免重复驱动 |
| 物理驱动候选 | 583 | 571 | 先烘焙或保留静止相对姿态，后做物理 |
| 其他待核对 | 66 | 0 | 包括链尾、道具控制和无直接权重节点，暂不删除 |
| Blender 虚拟辅助 | 24 | 0 | 无 PMX 同名轨道 |
| Blender 影子辅助 | 24 | 0 | 无 PMX 同名轨道 |

## VMD 接入顺序

- [ ] 使用与主体导出一致的 MMD Tools、比例 0.08 和骨架。按 CSV 的 VMD 日文名匹配 PMX，区分全角 ＩＫ 和半角 IK。保留未匹配项报告。表情轨按形态键名匹配，组合表情先解算为实际顶点形态键权重。
- [ ] 根运动检查 全ての親、センター、グルーブ、腰、下半身。脚部检查 左右足IK親、足ＩＫ、つま先ＩＫ 及足D、ひざD、足首D。处理肩P/C、腕捩、手捩、両目等联动。优先逐帧采样 Blender 求值后的姿态，避免在 C 中再解同一套 IK。
- [ ] 统一静止姿态和采样姿态的坐标。Blender 坐标转 pack 为 (X,Z,-Y)，位置使用 source.json 的 scale 与 shift。增量只缩放，不重复加 shift。局部增量矩阵为 inverse(rest_rel) × inverse(parent_pose) × pose，根骨略去 parent_pose。检查四元数相邻帧点积为非负，避免线性插值翻转。骨架根平移与骨骼平移只记录一次。
- [ ] 每帧按 pack 顺序写 798 × 10 + 66 + 3 = 8049 个标量。每骨依次为位置 xyz、四元数 wxyz、缩放 xyz，再写形态键和骨架根位置。默认四元数 (1,0,0,0)，缩放 (1,1,1)。
- [ ] BodyClip 小端 64 字节，格式 <4Ifi6IQ2I。字段依次为 name、n_frames、end、flags、fps、face_clip、chan0、kmask0、n_dense、prop0、n_props、category、dense0、reserved[2]。name 为字符串池偏移。帧数至少 1，end 取末帧索引，fps 使用实际采样率，无关联脸部动画时 face_clip=-1。循环位 1，根运动位 2，形态键位 4。
- [ ] clip_chan 每片段 8049 个 int32。非负为本帧稠密列，负数用 -1-code 索引 clip_const。clip_dense 按帧连续写 float32，dense0 为元素偏移。clip_kmask 每片段 865 字节，骨骼、形态键、根位置各一项。chan0、kmask0、prop0 同样按元素定位。未用 clip_props、clip_sets 保留空段。更新 TOC、info.n_chan、pack 和 look.side 的匹配标识。
- [x] 通用烘焙播放器已实现。真实 VMD 烘焙和校验仍需在获得动作文件后进行。
- [ ] 对照 Blender 的首帧、中帧、末帧，检查脚底漂移、左右手、表情、挂点及循环边界。

## 知更鸟动作重定向候选

保持流萤 pack 骨架顺序，使用映射表，避免直接修改名称破坏 VMD 匹配。下表 S 代表 L 或 R。

| Robin | 流萤 Blender |
|---|---|
| Bip001 / Bip001 Pelvis | 全ての親、センター / 腰、下半身 |
| Bip001 Spine、Spine1、Spine2 | 上半身、上半身2，按胸腰长度分配旋转 |
| Bip001 Neck、Head | 首、頭，頭 已在 pack 中别名为 Bip001 Head |
| Bip001 S Clavicle、UpperArm、Forearm、Hand | 肩.S、腕.S、ひじ.S、手首.S |
| Bip001 S Thigh、Calf、Foot、Toe0 | 足.S、ひざ.S、足首.S、つま先.S，检查实际承重 D 链 |
| Bip001 S Finger0 至 Finger4 及各节 | 親指、人指、中指、薬指、小指，按节和屈曲方向核对 |

先由双方 rest 矩阵计算对应骨骼局部轴基变换。统一 A/T 姿态、手掌朝向、骨骼 roll 与左右侧，再按基变换共轭旋转增量。保持目标骨长，按腿长比例缩放根位移，做脚底锁定。不要直接复制通道索引、知更鸟的弹簧数组或面部形态键编号。

