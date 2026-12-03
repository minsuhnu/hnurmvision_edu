# 装甲板检测与角点精确定位调研（传统视觉 + 深度学习检测器）

> 范围：仅调研与方案设计；未改代码、未运行仿真器/bench/训练。外部数字来自所链原文，内部数字来自仓库已验收文档；标"估计/待验证"者为推断，必须离线 GT 或 A/B 复核。四项记分：静3m(20)、静6m(20)、平4.5m(25)、旋4.5m(35)。

## 0. 结论先行

1. 真正伤成绩的是**沿灯条长轴的尺度误差**，不是角点共模平移：f=1303.675 时 6 m 灯条高约 11.4 px，1 px 长度误差≈8.8% 距离误差（推导见 [docs/lightbar_subpixel.md §5](../lightbar_subpixel.md)）；角度只受 δ/f 影响，可忽略。
2. 仓库已实测过"50% 剖面交点"端点法：无饱和合成图上端到端角点 p50 从 0.359 降到 0.058 px，但真实闭环同会话 A/B 旋转 56.8%→50.0/52.2%、平移 89.9/92.1%→73.9/79.9%（平移打车身 11/13→21/25，翻倍）（[§6.1](../lightbar_subpixel.md)）。即本仿真"平顶+辉光"下该方法有系统外移偏置，**不应直接开开关**，应先量偏置、换定位子。
3. 四项里旋转权重最大且最弱（修复命中判定后 best DPS 42.22→48.18，见 [README](../../README.md)）。检测侧性价比最高的是"配对正确率 + 旋转下灯条可用率 + 时序稳定"，不是极限亚像素。
4. 深度学习线 YOLO26n-pose 官方指标：2.9 M 参数/7.6 GFLOPs、CPU ONNX 40.3 ms、640 输入（[Ultralytics pose 文档](https://docs.ultralytics.com/tasks/pose.md)）。正式计分主推 opencv 线，故 pose 侧只做**零重训**的两阶段/后处理，重训类放 P2。

## 1. 技术清单

| # | 技术 | 原理（一句） | 文献/仓库 | 落地接口（文件/函数） | 预期收益（估计） | 成本 | 风险与仿真适配 | 验证（A/B） |
|---|---|---|---|---|---|---|---|---|
| S1 | 灰度∪色差混合掩膜 | 过曝中心 R≈B 使 B−R 断条；灰度阈值与色差阈值取并集 | [vision-code](https://github.com/pcpengchang/vision-code) | `detect_opencv()` [lesson03_detection.cpp:300](../../lessons/lesson03_detection.cpp) | 旋4.5 +1~3、静6 +0~2 DPS | 3 h | 灰度引入场地灯/反光伪条，须颜色二次校验；仿真单色光预计可控 | 离线 GT 召回/伪检 + 四项 |
| S2 | 自适应双阈值 | 按 ROI 差分图 p99/MAD 定阈值，替代固定 70/40 | [OpenCV 阈值](https://docs.opencv.org/4.x/d7/d4d/tutorial_py_thresholding.html) | 同上；`lesson03_detection_roi()` | 旋4.5 +0.5~2 | 2 h | 阈值呼吸需夹上下限，优先保召回 | 同 S1 |
| S3 | 匈牙利全局配对 | 灯条两两代价 + 虚拟节点求最小权匹配，替代贪心 | [scipy LSA](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.linear_sum_assignment.html)、[SORT](https://arxiv.org/abs/1602.00763) | `pair_light_masks()` [:120](../../lessons/lesson03_detection.cpp) | 旋4.5 +1~4、平4.5 +0.5~2 | 4 h | n≤10，O(n³) 可忽略；代价权重须标定 | GT 伪配对率 + 四项 |
| S4 | 旋转先验配对 | 用整车旋转模型预测槽位投影，给候选打一致性分 | [rotation_model](../../include/rotation_model.hpp) | `match_rotation_slot()` [lesson04_runtime.cpp:695](../../src/lesson04_runtime.cpp) | 旋4.5 +1~3 | 3 h | 仅旋转模型有效时生效 | 旋转 A/B |
| S5 | 预测 ROI + 时序一致性 | 每帧用跟踪预测框裁 ROI 检测，空检才全帧；跨帧迟滞配对 | [SORT](https://arxiv.org/abs/1602.00763) | [realtime_processor.cpp:129](../../src/realtime_processor.cpp) / `update_lightbar_track()` | 平4.5 +1~3、旋4.5 +1~3（延迟/漏检） | 6 h | ROI 漂移会丢目标，必须失败回退 | 四项 + 空检率 |
| S6 | 粘连灯条再分割 | 粘连块按垂直投影谷/距离变换分水岭切开 | [OpenCV 分水岭](https://docs.opencv.org/4.x/d3/d2a/group__imgproc__misc.html) | `pair_light_masks()` 的 split_merged_bars 分支 | 旋4.5 +0.5~2 | 6 h | 仅侧视出现，误分风险 | 旋转 A/B |
| S7 | 端点=梯度峰值/边线交点 | 用 Φ 边模型过零点（斜率最大）或长边拟合交点定端点，替代 50% 交点 | [Steger 1998](https://doi.org/10.1109/34.659930)、[cornerSubPix 公式](https://raw.githubusercontent.com/opencv/opencv/4.x/modules/imgproc/include/opencv2/imgproc.hpp) | `refine_lightbar_endpoints()` [lightbar_refine.cpp:82](../../src/lightbar_refine.cpp) | 旋4.5 +1~4、静6 +1~4（去偏置后） | 4 h | 1–2 px 宽条梯度噪声大；须先离线标偏置 | GT 角点/长度偏置 + 四项 |
| S8 | 投影角点精修 | 首解 PnP 后把 3D 角点投到灰度图，±4 px 内正交梯度迭代，再解一次 PnP | [cornerSubPix](https://docs.opencv.org/4.0.0-beta/dd/d92/tutorial_corner_subpixels.html) | `update_lightbar_track()` [lesson04_runtime.cpp:711](../../src/lesson04_runtime.cpp) | 静6 +0.5~2、旋4.5 +0.5~2 | 4 h | 6 m 角点仅 2–3 px，梯度弱，必须门控回退 | 离线角点 + 四项 |
| S9 | 二阶段小目标 | 全帧检出后裁 ROI 放大到 640 再推理一次（SAHI 思想） | [SAHI](https://arxiv.org/abs/2202.06934) | `detect_pose()` [:354](../../lessons/lesson03_detection.cpp) + [pose_forward()](../../src/pose_inference.cpp)（socket 接受任意 640 blob） | 静6/hybrid +0~2 | 4 h | CPU ONNX 单帧 40.3 ms，二次推理延迟×2；只在远距/空检触发 | hybrid 6 m A/B |
| S10 | OKS/关键点一致性 NMS | 用关键点相似度重打分并抑制重复框 | [Ultralytics pose](https://docs.ultralytics.com/tasks/pose.md) | `detect_pose()` 的 per-class NMS 之后 | hybrid 平/旋 +0.5~2 | 3 h | 关键点质量一般时收益不确定 | hybrid 四项 |
| S11 | 双线后融合 | opencv 与 pose 四角点按距离/形状加权融合，冲突交给跟踪层 | [WBF](https://arxiv.org/abs/1910.13302) | `hybrid_detection` [hybrid_classifier.cpp](../../src/hybrid_classifier.cpp) | 平4.5 +1~3、旋4.5 +1~3 | 6 h | 两线延迟/抖动不同步 | 交叉 A/B |
| S12 | 多帧尺度约束 | 灯条高为物理常量，yaw 稳定时对长度做中值/EMA | [SORT](https://arxiv.org/abs/1602.00763) | `update_lightbar_track()` / motion_predictor | 静6 +0.5~2、旋4.5 +0.5~2 | 3 h | 俯仰/侧视投影变化时误平滑 | 离线长度序列 + 四项 |

### 1.1 三类运动状态的失效模式与对策

- **静止**：误差主要来自亮度呼吸→固定阈值把灯条削短（实测竖直抖 1.88 px，[§1](../lightbar_subpixel.md)）。对策 S7/S12；不要再多帧平均角点，跟踪层已吸收。
- **平移**：像移速度 v·f/Z（1 m/s@4.5 m≈290 px/s，几何估算），模糊/漏检产生 coast。对策 S5 预测 ROI + 时序门控，检测端不追单帧极限。
- **旋转**：侧视粘连（S6）、跨板伪配对（S3/S4）、过曝断条（S1）、灯条变短；权重 35，是检测侧主战场。

## 2. 关键公式与伪代码

### 2.1 "平顶+辉光"下 50% 交点为何系统性外移

设沿长轴亮度为理想台阶与窄 PSF 卷积，再叠宽光晕 G(t)，传感器在 255 截断：

`P(t) = min(255, A·[Φ((t+L/2)/σe) − Φ((t−L/2)/σe)] + G(t) + b)`

代码取中段峰 P̂=255（平顶饱和）、局部背景 b̂，门槛 T=b̂+0.5(P̂−b̂)=b̂+127.5。真实幅值 A>255 时 T 低于真实半幅 A/2；在单调下降沿上，更低的等值点必落在几何端点之外。光晕又使下降沿变成缓尾，交点沿缓尾进一步外推。单端偏置约 0.2σeff 量级（σeff 为 PSF+光晕等效宽度）：σeff=2 px 时约 0.4 px/端、长度 +0.8 px，6 m 灯条 11.4 px 对应约 7% 距离偏短（解析估算，方向与内部 A/B 一致，绝对量待标定）。

要点：亮度呼吸只改 A，不改被截断的平台 255 与门槛 127.5，所以偏置是**常值**，多帧平均消不掉；它又随距离/视角（像素覆盖率、光晕占比）变化，单场景标定覆盖不了四项——这解释了无饱和合成图改善 5–6×、真实仿真反而退步。旁证：RM 社区亦报告过曝时灯条中心 R=B、色差二值化会断条（[vision-code](https://github.com/pcpengchang/vision-code)）。

### 2.2 替代定位子（按稳健性排序）

1. **梯度峰值/Φ 过零点**：argmax_t |∂P/∂t| 对幅值 A 与截断不敏感（截断只发生在平台，不改变沿上的过零点）；横向先平均、沿轴求导，三点抛物线插值到 0.1 px。残余偏置来自光晕不对称，量级应远小于 50% 交点（待标定）。
2. **正交边缘拟合 + 最小二乘交点**：两条长边各取梯度脊点做 TLS 直线 n·p=ρ，四角=长边×端边交点；适合宽度≥3 px，端边对比弱时仅作校验。
3. **灰度重心**：c=Σw·p/Σw 只适合灯条中心/粗长度，不能直接给端点（光晕不对称会拉偏）。
4. **标定偏置**：用文末附录的 GT 通道测 δ(Z,θ) 并拟合小模型，作为 1/2 的常数修正，比一次全局 δ 稳。

### 2.3 可直接实现的 C++/OpenCV 伪代码

```cpp
// 端点精修 v2：剖面 -> 平滑 -> 两端梯度峰 -> 抛物线亚像素 -> 标定偏置 -> 一致性门
// 约定：u 为单位长轴且指向"下"，top = c - u*L/2，bottom = c + u*L/2（与检测层一致）
struct RefineV2Options {
  float step_px = 0.25f;        // 沿轴采样步长
  int   width_samples = 5;      // 垂直轴平均条数
  float edge_window_px = 3.0f;  // 在期望端点 ± 该范围找梯度峰
  int   smooth_radius = 2;      // 1D 高斯平滑半径（σ≈1 px）
  float min_grad = 2.0f;        // 峰值梯度下限（DN/px），弱边缘回退
  float bias_top_px = 0.0f;     // 离线标定偏置（GT capture 拟合），单位 px，沿 u
  float bias_bottom_px = 0.0f;
  float max_shift_px = 3.5f;    // 相对 minAreaRect 端点最大位移
  float min_len_scale = 0.55f, max_len_scale = 1.60f;
};

static float bilinear(const cv::Mat& m, float x, float y) {
  const int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
  const int x1 = std::min(x0 + 1, m.cols - 1), y1 = std::min(y0 + 1, m.rows - 1);
  const float fx = x - x0, fy = y - y0;
  auto at = [&](int xx, int yy) {
    return m.depth() == CV_32F ? m.at<float>(yy, xx) : (float)m.at<uchar>(yy, xx);
  };
  const float a = at(x0, y0) * (1 - fx) + at(x1, y0) * fx;
  const float b = at(x0, y1) * (1 - fx) + at(x1, y1) * fx;
  return a * (1 - fy) + b * fy;
}

// 返回 false 时调用方保留 minAreaRect 端点（fail-safe）
static bool refine_bar_endpoints_v2(const cv::Mat& img, const cv::Point2f& c,
                                    cv::Point2f u, float L0, float W,
                                    const RefineV2Options& o,
                                    cv::Point2f* top, cv::Point2f* bottom, float* len) {
  if (img.empty() || (img.depth() != CV_8U && img.depth() != CV_32F) ||
      img.channels() != 1 || !std::isfinite(L0) || L0 < 6.f) return false;
  const float un = cv::norm(u); if (un < 1e-6f) return false;
  u *= 1.f / un;
  const cv::Point2f n(-u.y, u.x);
  const float half = 0.5f * L0 + std::max(4.f, 0.35f * L0);
  const float step = std::clamp(o.step_px, 0.1f, 0.5f);
  const int N = (int)std::lround(2 * half / step) | 1;   // 奇数，保证 t=0 有采样
  if (N < 9) return false;
  const float half_w = std::max(0.5f, 0.5f * W);

  // 1) 采样剖面 P(t)：横向 5 条平均，越界立即回退（ROI 贴边不精修）
  std::vector<float> P(N, 0.f);
  for (int i = 0; i < N; ++i) {
    const float t = -half + i * step;
    const cv::Point2f base = c + u * t;
    float sum = 0.f;
    for (int j = 0; j < o.width_samples; ++j) {
      const float f = o.width_samples == 1 ? 0.f
          : 2.f * j / (o.width_samples - 1) - 1.f;
      const cv::Point2f q = base + n * (f * half_w);
      if (q.x < 0.f || q.y < 0.f || q.x > img.cols - 1.f || q.y > img.rows - 1.f)
        return false;
      sum += bilinear(img, q.x, q.y);
    }
    P[i] = sum / o.width_samples;
  }
  // 2) 1D 高斯平滑 + 中心差分
  std::vector<float> S(N, 0.f), D(N, 0.f);
  const int k = std::clamp(o.smooth_radius, 1, 4);
  for (int i = 0; i < N; ++i) {
    float ws = 0.f, vs = 0.f;
    for (int d = -k; d <= k; ++d) {
      const int j = std::clamp(i + d, 0, N - 1);
      const float w = std::exp(-0.5f * (d * d) / (0.5f * k * k));
      vs += P[j] * w; ws += w;
    }
    S[i] = vs / ws;
  }
  for (int i = 1; i < N - 1; ++i) D[i] = (S[i + 1] - S[i - 1]) / (2.f * step);

  // 3) 端点窗口内找 |D| 峰；抛物线插值得到亚像素过零点
  const int mid = N / 2;
  const int halfL = (int)std::lround(0.5f * L0 / step);
  const int win   = std::max(1, (int)std::lround(o.edge_window_px / step));
  auto find_peak = [&](int lo, int hi, float sign, float* t_out) -> bool {
    lo = std::max(1, lo); hi = std::min(N - 2, hi);
    int best = -1; float bv = 0.f;
    for (int i = lo; i <= hi; ++i) {
      const float v = sign * D[i];
      if (v > bv) { bv = v; best = i; }
    }
    if (best < 0 || bv < o.min_grad) return false;
    const float a = sign * D[best - 1], b = sign * D[best], cc = sign * D[best + 1];
    const float den = a - 2.f * b + cc;
    const float frac = std::fabs(den) > 1e-6f ? 0.5f * (a - cc) / den : 0.f;
    *t_out = (best - mid) * step + std::clamp(frac, -0.5f, 0.5f) * step;
    return true;
  };
  float tL = 0.f, tR = 0.f;
  // top 端：t≈-L0/2，沿 +u 方向强度上升 => D>0；bottom 端 D<0
  if (!find_peak(mid - halfL - win, mid - halfL + win, +1.f, &tL)) return false;
  if (!find_peak(mid + halfL - win, mid + halfL + win, -1.f, &tR)) return false;

  // 4) 标定偏置（默认 0，由离线 GT 拟合）；5) 一致性门
  tL += o.bias_top_px;
  tR += o.bias_bottom_px;
  const float refined = tR - tL;
  if (refined < o.min_len_scale * L0 || refined > o.max_len_scale * L0) return false;
  if (std::fabs(tL + 0.5f * L0) > o.max_shift_px ||
      std::fabs(tR - 0.5f * L0) > o.max_shift_px) return false;

  *top = c + u * tL; *bottom = c + u * tR; *len = refined;
  return true;
}

// 可选：正交边缘 TLS 直线拟合，四角 = 长边 × 端边交点（宽≥3px 才用）
struct Line2f { cv::Point2f n; float rho; };   // n·p = rho，|n|=1
static bool fit_line_tls(const std::vector<cv::Point2f>& p, Line2f* out) {
  if (p.size() < 4) return false;
  cv::Point2f m(0, 0); for (const auto& q : p) m += q; m *= 1.f / p.size();
  double sxx = 0, sxy = 0, syy = 0;
  for (const auto& q : p) {
    const double dx = q.x - m.x, dy = q.y - m.y;
    sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
  }
  cv::Mat cov = (cv::Mat_<double>(2, 2) << sxx, sxy, sxy, syy);
  cv::Mat w, v; cv::eigen(cov, w, v);           // 行向量按特征值降序
  out->n = cv::Point2f((float)v.at(1, 0), (float)v.at(1, 1));  // 最小特征值 = 法向
  out->rho = out->n.dot(m);
  return std::isfinite(out->rho);
}
// 交点：解 [n1; n2] p = [rho1; rho2]
static bool intersect(const Line2f& a, const Line2f& b, cv::Point2f* x) {
  const double det = a.n.x * b.n.y - a.n.y * b.n.x;
  if (std::fabs(det) < 1e-6) return false;
  x->x = (float)((a.rho * b.n.y - b.rho * a.n.y) / det);
  x->y = (float)((a.n.x * b.rho - b.n.x * a.rho) / det);
  return true;
}
```

**投影角点精修（S8）**：首解 PnP 后，把装甲四角 3D 点投影到图像，用 `cv::cornerSubPix(gray, corners, {4,4}, {-1,-1}, {EPS|COUNT, 5, 0.03})` 迭代；必须加两道门——窗口内梯度能量低于阈值或位移 >2 px 就整块回退。cornerSubPix 的迭代式是 q=(Σ DIᵢDIᵢᵀ)⁻¹Σ DIᵢDIᵢᵀpᵢ（[OpenCV 实现注释](https://raw.githubusercontent.com/opencv/opencv/4.x/modules/imgproc/include/opencv2/imgproc.hpp)），即"到邻域内梯度正交"的最小二乘；注意用灰度图而非差分图，且窗口别开大，避免被装甲数字边缘吸走。

### 2.4 配对：从贪心到全局最优

对灯条集合构造代价
`C[i][j] = w_l·|ΔL|/L̄ + w_y·|Δy|/L̄ + w_o·(1−uᵢ·uⱼ) + w_h·|bar_h−h0| + w_c·[color≠] + w_r·(1−cosΔθ_rot)`
硬门限沿用现有（length_ratio、horizontal、vertical、alignment）。灯条允许"不配"，故补到方阵：m=n+k 个虚拟节点，含虚拟的 C→τ；求 min ΣCᵢⱼXᵢⱼ，只接受 Cᵢⱼ<τ 的匹配。建议 w=(0.4,0.3,1.0,0.3,2.0,0.5)、τ=1.0，先由 GT 统计标定。一帧最多约 12 条灯条，匈牙利 O(n³) 每帧 <0.05 ms，可忽略；不要用"最近邻贪心"，它在本项目已被证明会把相邻两块板的内侧灯条抢先配成伪装甲（[DetectionOptions 注释](../../include/types.hpp)）。

### 2.5 6 m 小目标与二阶段

全帧 letterbox 640/1600=0.4，6 m 灯条 11.4 px→4.6 px，落入 stride 8 的同一 cell，关键点量化下界约半个 cell（原图约 8 px）。把 ROI（约 80×60 原图像素）放大到 640 再推理，等效关键点分辨率放大 8×（信息不增，但解码误差从 cell 量化变为连续回归）；只在 range>5 m 或全帧空检时触发。SAHI 的切片/重叠/合并策略见 [2202.06934](https://arxiv.org/abs/2202.06934)。YOLOv8/v11-pose 的关键点分支同为 anchor-free 直接回归（每 cell 输出 k×2 偏移），YOLO26 保留该路线并加入 NMS-free 双头与 STAL 小目标正样本分配，适合后续 6 m 重训（[YOLO26 文档](https://docs.ultralytics.com/models/yolo26.md)、[论文](https://arxiv.org/abs/2606.03748)）。

## 3. 不值得做（明确否决）

1. **直接把 `detection.lightbar_subpixel` 默认打开**：已有同会话负 A/B（[§6.1](../lightbar_subpixel.md)），方向明确；先做 S7 偏置标定再替换。
2. **Real-ESRGAN 超分前置**：评分路径是 opencv CPU，实时超分不可行；生成式超分还会"造"边缘、破坏 PnP 尺度（[2107.10833](https://arxiv.org/abs/2107.10833)）。
3. **全帧 TTA（flip/多尺度）**：10 Hz 预算下成本×2–3（[Ultralytics 文档](https://docs.ultralytics.com/modes/predict/)），收益无证据；只在离线评测做。
4. **全帧 Steger/Hessian 线提取**：1600×900 全图二阶导+非极大抑制延迟远超阈值+轮廓，且 1 px 宽条二阶导噪声大；只值得在 ROI 内做（[Steger](https://doi.org/10.1109/34.659930)）。
5. **灰度模板匹配找角点**：距离/视角/曝光逐帧变，模板需多尺度多姿态库，等价于退化的相关跟踪（[OpenCV matchTemplate](https://docs.opencv.org/4.x/d4/dc6/tutorial_py_template_matching.html)）；成本高、不可解释。
6. **用 HRNet-W32 替换 YOLO26n-pose**：参数量/CPU 延迟不可行（[HRNet](https://arxiv.org/abs/1908.07919)），且本项目只有 4 个有序角点，高分辨率收益可被 ROI 二阶段覆盖。
7. **追求 0.05 px 角点**：已低于 8 bit/噪声地板，跟踪层会吸收；先消配对错误与尺度偏置。

## 4. 优先级

**P0（先做，离线可验证）**
- P0-1 S1+S3：灰度∪色差掩膜 + 匈牙利全局配对（约 7 h）。旋转权重最大、失败成本最高；离线 GT 可量化伪配对率，在线四项可回滚。
- P0-2 用 GT 通道量三种端点（50% 交点/minAreaRect/梯度峰值）的长度偏置（约 3 h，纯离线），再决定 S7 实现；不量不写。
- P0-3 S5 预测 ROI + 时序一致性（约 6 h）：同时改善漏检与延迟，是旋转/平移的通用底座。

**P1（按 A/B 排序）**：S4 旋转先验配对（3 h）、S8 投影角点精修（4 h）、S12 多帧尺度约束（3 h）、S9 二阶段小目标（4 h）、S2 自适应阈值（2 h）。

**P2（重训/高成本，先不动）**：S6 粘连分割（仅侧视）、S10 OKS-NMS、S11 双线融合、SimCC/DFT 坐标分类头重训（16–24 h GPU，需要权重与训练环境）、边线交点全实现。

## 5. 三个最强相关开源/论文拆解

1. **K-Vision（RM 装甲板关键点检测框架）** [repo](https://github.com/Kielas520/K-Vision)：13 类含负样本（灯管/反光带），4 点标签（class,color/vis,x1..y4），CPU/GPU 双阶段增强（背景替换 0.85、遮挡 0.8、透视 0.5），ONNX/TorchScript 导出。可借鉴：负样本类显式建模（可替代手工伪配对规则）、背景/遮挡增强补仿真域差、翻转时同步翻转关键点顺序（与 `detect_pose()` 的 `point_order` 同类问题）。
2. **SAHI（切片推理）** [repo](https://github.com/obss/sahi) / [paper](https://arxiv.org/abs/2202.06934)：大图切重叠 patch 逐块推理再合并，专治小目标；本项目对应远距 ROI 二次推理（S9），注意重叠与跨块重复需按类 NMS。
3. **SimCC（坐标分类）** [paper](https://arxiv.org/abs/2107.03332)：把关键点回归改成 x/y 两轴分箱分类+期望解码，低分辨率输入下显著优于热图、量化误差更低；对 80/40/20（stride 8/16/32）的提醒是——当前直接回归偏移在小目标上受 cell 量化限制，若要重训可把 keypoint 头改成两轴分布头（SimCC/DFT），成本在训练侧。

## 附：验证协议（A/B 设计）

- 离线 GT：`daedalus --audit-capture-out` 已能产出真实场景 RGB + 每帧 metadata 的 `targets[].POSITION_O_planar_m` 四角真值与 `camera.K_actual_from_projection`（[docs/round19_dataset_capture.md](../round19_dataset_capture.md)），把真值投影回像素即得角点 GT；用 `experiments/replay_detection.cpp` 离线跑检测（当前只输出中心，需扩展输出四角才可算角点误差）。
- 离线指标：每帧角点误差 p50/p90、灯条长度偏置（均值/标准差）、召回/伪检、跨板伪配对率、PnP 距离偏置 vs 真值 Z。
- 在线：同一二进制/配置，每项 2 attempts×20 s，opencv 与 hybrid 分开；对比面板命中率、DPS、Body 命中、`roi_recovery` 比例；任一退化即用环境变量回滚。注意 P0-2 和 §6.1 的旧 A/B 早于命中判定修复，QF 会放大会话噪声，必须在新版复验。
