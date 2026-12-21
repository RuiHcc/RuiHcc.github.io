---
title: "论文学习：FAST-LIO1&2"
date: 2026-11-20
draft: false
summary: ""
tags:
  - ROS
  - Robotics
  - SLAM
categories:
  - Robotics
---

# FAST-LIO1整体架构：
FAST-LIO 1 是一个紧耦合的 LiDAR–IMU 里程计与建图系统。它以 LiDAR 扫描帧为单位更新状态：IMU 在两帧之间高频传播，给出当前帧末的状态先验（**先验估计**）；LiDAR 用当前帧特征点与地图之间的几何残差，通过迭代扩展卡尔曼滤波（iEKF）修正状态。修正后的位姿用于输出里程计和更新地图。

![Fast_lio1整体架构](images\Fast_lio1整体架构.png)

引用之前在滤波器章节中整理的结构：按时间顺序，每一帧的流程是这样的：

1. **IMU 传播，得到先验。** 从上一帧的后验状态出发，把高频 IMU 的角速度和加速度代入运动学模型，逐个采样往前推。推到当前 LiDAR 帧的结束时刻，就得到先验状态 $x^-$ 和协方差 $P^-$。这里的状态包含位姿，也包含速度、IMU 零偏和重力。
2. **LiDAR 累积成帧、提取特征、去畸变。** 在一段扫描时间内把陆续到达的点积攒成一帧，从中提取平面点和边缘点。再利用 IMU 估计的帧内运动，把这些特征点统一到帧末时刻的雷达坐标系。
3. **投到已有地图，计算残差。** 第一轮用 $x^-$ 里的**位置和姿态**把特征点变换到全局坐标系，在已有地图中找对应的平面或边线，计算点偏离它们多少。原公式中的 $z-Hx^-$ 在这里对应的是**创新量**。由于论文把 $\mathbf z^\kappa$ 定义为当前位姿算出的几何偏差，而理想偏差为零，所以第一轮的创新量是 $0-\mathbf z^0$，修正量就是 $-K\mathbf z^0$。
4. **用 $K$ 迭代修正，得到后验。** 在修正后的位姿处重新计算残差、雅可比矩阵和卡尔曼增益，再继续修正。论文提出的 $K$ 公式与标准公式等价，把主要的矩阵求解放在 **18 维状态空间**里，从而降低了处理大量点云残差的计算开销。收敛后得到这一帧的后验状态和协方差，再用后验位姿更新地图。

这样就闭环了：**这一帧的后验估计，是下一帧 IMU 传播的起点；这一帧更新后的地图，是后续点云匹配的参考。** 

# 核心要点：
reference:  https://zhuanlan.zhihu.com/p/587500859

梳理完了整个卡尔曼滤波框架，接下来整理5个核心要点：
- 1 **IMU 前向传播**：怎么从上一帧后验出发，用两帧之间的 IMU 数据推到当前帧末？状态和协方差分别怎么传播？
- 2 **点云预处理与去畸变**：怎么把原始点累积成帧，从中选出平面点和边缘点？怎么用点的采样时间和 IMU 估计的帧内运动，把各特征点统一到帧末坐标系？
- 3 **点云匹配与残差**：	怎么用当前位姿把点投到地图里，找对应的平面或边线？残差怎么计算？位姿稍微变动时，残差怎么变，也就是雅可比 $\mathbf H$ 怎么来的？
- 4 **iEKF 迭代更新**：怎么结合残差、$\mathbf H$、先验协方差和观测噪声算出修正量？为什么同一帧要反复线性化？新的 $K$ 公式节省了哪部分计算？
- 5 **地图维护**：	匹配时怎么查询历史地图？当前帧的特征点什么时候加入地图？加入时用的是哪个位姿？

## **IMU 前向传播**
前向传播包含两部分内容：

一 通过IMU积分计算先验位姿估计 $x^-$ ,后续会通过这个状态量反向传播来补偿运动失真。公式如下：
$$
\hat{\mathbf{x}}_{i+1}
= \hat{\mathbf{x}}_i \boxplus
  \left(\Delta t\,\mathbf{f}(\hat{\mathbf{x}}_i,\mathbf{u}_i,\mathbf{0})\right);
\quad
\hat{\mathbf{x}}_0 = \bar{\mathbf{x}}_{k-1}.
$$

二 传播误差值，并计算对应的协方差矩阵：
文中使用的是误差状态卡尔曼滤波器（ESKF）以误差量作为估目标，但由于我们并不知道gt真值，所以用对应的协方差矩阵来评判置信度：
$$
\begin{aligned}
\tilde{\mathbf{x}}_{i+1}
&= \mathbf{x}_{i+1} \boxminus \hat{\mathbf{x}}_{i+1} \\
&= \left(\mathbf{x}_i \boxplus \Delta t\,\mathbf{f}
    \left(\mathbf{x}_i,\mathbf{u}_i,\mathbf{w}_i\right)\right)
   \boxminus
   \left(\hat{\mathbf{x}}_i \boxplus \Delta t\,\mathbf{f}
    \left(\hat{\mathbf{x}}_i,\mathbf{u}_i,\mathbf{0}\right)\right) \\
&\simeq \mathbf{F}_{\tilde{\mathbf{x}}}\tilde{\mathbf{x}}_i
    + \mathbf{F}_{\mathbf{w}}\mathbf{w}_i.
\end{aligned}
$$

$$
\hat{\mathbf{P}}_{i+1}
= \mathbf{F}_{\tilde{\mathbf{x}}}\hat{\mathbf{P}}_i
  \mathbf{F}_{\tilde{\mathbf{x}}}^{T}
+ \mathbf{F}_{\mathbf{w}}\mathbf{Q}\mathbf{F}_{\mathbf{w}}^{T}
\;;\quad
\hat{\mathbf{P}}_0 = \overline{\mathbf{P}}_{k-1}.
$$
至此，前向传播得到了两个结果：先验状态估计$x^-$ 和 gt真值与估计之间误差的协方差$P^-$

---
## **点云预处理与去畸变**
### 预处理：
1. 原始点云200Hz采样频率，论文中说采用积累20ms（50Hz）的方式收集的点云作为一个 '**scan**'
2. 从原始点云中提取 平面点+边缘点（LOAM）；假设总共m个特征点，每个特征点的时间戳为$p_j$ 每一帧imu的时间戳为 $t_j$
3. 最后一个特征点是一次 '**scan**'的终点 $p_m = t_k$

### 反向传播和去运动畸变
由于雷达的点云每个点采样的时间不同，同时雷达在运动，会导致运动失真，论文的做法是把每个点转到 $t_k$ 
![去畸变](images/反向传播运动补偿.png)
**重点！！** 这里要好好理解一下上面这个图

反向传播仍然用 IMU 的角速度和加速度作为输入。两帧 IMU 采样之间通常有多个 LiDAR 特征点，每个点都有自己的采样时刻。去畸变的目标，是把这些点统一移动到当前 LiDAR 扫描结束时刻 $t_k$ 去修正运动造成的位移

对照图里的两种箭头来看。
- 绿色箭头向左，推的是**机器人状态**。 从帧末往回推，求出机器人在每个特征点采样时刻的位姿，以及它相对于帧末位姿的变换。
$$
\hat{\mathbf{x}}_{j-1}
= \hat{\mathbf{x}}_j \boxplus
  \left(-\Delta t\,\mathbf{f}(\hat{\mathbf{x}}_j,\mathbf{u}_j,\mathbf{0})\right)
$$

- 蓝色箭头向右，变换的是**点的坐标**。 一旦知道某个点采到时雷达在哪里，就能把该点从采样时的雷达坐标系直接变换到帧末坐标系。
---
## **点云匹配与残差**

残差计算的数学理论依据：直接用**投影公式** $d = (p-m)* n$ ，n为法向量，无论是对平面特征(plane)还是边特征(edge)

核心都是：**先做坐标差，再和单位法向量点乘**。这里的 $q_j$ 是地图中**对应平面上的一个参考点**。地图近邻点的作用是确定这个局部平面，每轮滤波则把通过筛选的特征点残差一起用于更新位姿。

以平面特征为例，式 (12) 可以写成
$$
z_j^\kappa
=
\underbrace{\mathbf u_j^\top}_{\text{单位法向量}}
\underbrace{\left({}^{G}\hat{\mathbf p}_{f_j}^{\kappa}-{}^{G}\mathbf q_j\right)}_{\text{从平面参考点指向当前特征点的向量}}
$$
- ${}^{G}\hat{\mathbf p}_{f_j}^{\kappa}$ 是**当前扫描的第 $j$ 个特征点**。先去畸变，再用第 $\kappa$ 轮估计的位姿把它变换到地图坐标系 $G$。
- ${}^{G}\mathbf q_j$ 是**对应局部平面上的一个点**。算法先在地图中查找若干近邻特征点，用这些点确定局部平面，再得到平面上的参考点和法向量。

以上，是单个特征点如何计算残差，接下来是如何利用大量特征点的残差，反过来修正机器人的位姿。

假设我们现在经过 IMU 前向传播、点云运动补偿之后，我们得到了当前帧的 1000 个特征点。

然后当前的机器人状态估计也称为先验估计 $\hat{\mathbf x}_k^\kappa$ 我们利用这个状态下的旋转和平移矩阵，将这1000个特征点转移到世界坐标系下面，接下来，对每个特征点分别执行以下操作：
1. 在地图中搜索近邻点。
2. 利用近邻点确定对应的平面或者直线。
3. 计算当前特征点到对应平面或者直线的残差，对应前面的公式(12) 。
4. 剔除不符合条件的特征点。
5. 为有效特征点计算对应的雅可比矩阵。

那么假设 得到800 个独立计算出来的标量残差。接下来我们要对残差标量做堆叠，所谓堆叠（Stacking），其实就是将每个残差按照顺序排列成一个大的列向量。
$$
\boxed{
\mathbf z_k^\kappa=
\begin{bmatrix}
z_1^\kappa\\
z_2^\kappa\\
z_3^\kappa\\
\vdots\\
z_m^\kappa
\end{bmatrix}
}
$$
这就是当前迭代的**整体残差向量（Residual Vector）**。
现在我们有了残差还不够，因为没法回答这个残差和机器人状态之间的关系，这就要引出雅可比矩阵 $H_j^\kappa$。(雅可比矩阵是对每个特征点的残差函数，分别关于机器人各个状态变量求一阶偏导数得到的矩阵。)

残差告诉我们当前偏了多少，雅可比矩阵告诉我们改变机器人的各个状态量，会使这个残差发生怎样的变化。

举个例子来说，只一个二维平面运动，机器人的状态为
$$
\mathbf x=
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$
其中：
- $x$ 为横向位置。
- $y$ 为纵向位置。
- $\theta$ 为旋转角度。
当前我们希望求出一个状态修正量
$$
\delta\mathbf x=
\begin{bmatrix}
\delta x\\
\delta y\\
\delta\theta
\end{bmatrix}
$$
那么，第 $j$ 个特征点对应的雅可比矩阵就是
$$
\boxed{
\mathbf H_j=
\begin{bmatrix}
\frac{\partial z_j}{\partial x}
&
\frac{\partial z_j}{\partial y}
&
\frac{\partial z_j}{\partial\theta}
\end{bmatrix}
}
$$
每一个偏导数都有明确的物理意义。

根据泰勒展开公式：
$$
\boxed{
z_j^{new}
\approx
z_j^\kappa+
\mathbf H_j^\kappa\delta\mathbf x
}
$$

理想情况下，特征点应该落在对应的平面上，我们希望修正后的残差尽可能接近零。

因此有

$$0\approx z_j^\kappa+
\mathbf H_j^\kappa\delta\mathbf x$$

考虑测量噪声之后，就得到了 FAST-LIO 论文中的式 (14)。

$$\boxed{
0\simeq z_j^\kappa+
\mathbf H_j^\kappa
\tilde{\mathbf x}_k^\kappa+v_j
}
\tag{14}$$

这里论文中的 $\tilde{\mathbf x}_k^\kappa$ 就是相对于当前迭代状态的**误差状态**，*我们希望通过求解它来修正当前估计*。即已知残差 $z_j^\kappa$ 和雅可比矩阵求解误差 $\delta\mathbf x$ ，将它作用于当前状态估计，经过迭代收敛后，才得到系统的后验状态估计。

总结一下，
1. 计算每个点的残差
2. 计算每个点的雅可比矩阵H
3. 将每个点的残差和雅可比矩阵进行堆叠
4. 求解机器人的状态修正量 $\delta\mathbf x$

---

## iEKF 迭代更新
<!-- ![EKF 和 iEKF 的区别](images/iEKF和EKF区别.png) -->

**iEKF 迭代更新**：怎么结合残差、$\mathbf H$、先验协方差和观测噪声算出修正量？为什么同一帧要反复线性化？新的 $K$ 公式节省了哪部分计算？

接下来分析如何结合残差、$\mathbf H$、先验协方差和观测噪声算出修正量？

从式 (14) 出发
$$
0\simeq \mathbf z_j^\kappa+
\mathbf H_j^\kappa\delta\mathbf x+
\mathbf v_j
\tag{14}
$$
此时我们已经获得：
- $\mathbf z_j^\kappa$：已知的残差。
- $\mathbf H_j^\kappa$：已知的雅可比矩阵。
- $\mathbf v_j$：未知的观测噪声，但已知其统计特性。
- $\delta\mathbf x$：待求解的状态修正量。
假设不存在噪声，且线性化模型准确，那么我们希望直接求解：
$$
\mathbf H\delta\mathbf x=-\mathbf z
$$
但是实际情况下存在三个问题：
- 观测噪声：无法得知每个特征点具体的噪声值。
- 方程超定：例如有 800 个平面特征点，却只有 18 个待求解的状态增量分量，各个方程通常无法同时精确满足。
- IMU 先验约束：还需要考虑 IMU 预测状态及其可信程度。

所以，我们将求解方程的问题转化为求解代价函数最小值的问题，也就是论文中的公式 (17)
$$
\boxed{
\delta\mathbf x^*=
\arg\min_{\delta\mathbf x}
\left(
\underbrace{
\delta\mathbf x^\top
\mathbf P^{-1}
\delta\mathbf x
}_{\text{IMU 先验代价}}
+
\underbrace{
(\mathbf z+\mathbf H\delta\mathbf x)^\top
\mathbf R^{-1}
(\mathbf z+\mathbf H\delta\mathbf x)
}_{\text{LiDAR 观测代价}}
\right)
}
$$
这个目标函数包含两个部分：
- 第一项为 IMU 提供的先验约束。
- 第二项为 LiDAR 提供的观测约束。

这就是一个带先验约束的加权最小二乘问题（Weighted Least Squares）。
在高斯噪声及相应独立性假设下，它也等价于最大后验估计（MAP）。

然后就是如何求解这个最优的 $\delta\mathbf x^*$ ，论文中没有给出详细的推导，但整体的证明非常复杂，可以让gpt给推导，(简单来说就是对目标函数关于 $\delta\mathbf x$ 求导)，给出最终的结论，论文中的公式 (18)：

$$
\boxed{
\begin{aligned}
\mathbf K
&=\mathbf P\mathbf H^T
(\mathbf H\mathbf P\mathbf H^T+\mathbf R)^{-1}
\\[8pt]
\hat{\mathbf x}_k^{\kappa+1}
&=
\hat{\mathbf x}_k^\kappa
\boxplus
\Big[
-\mathbf K\mathbf z_k^\kappa
-(\mathbf I-\mathbf K\mathbf H)
(\mathbf J^\kappa)^{-1}
(\hat{\mathbf x}_k^\kappa\boxminus\hat{\mathbf x}_k)
\Big]
\end{aligned}
}
\tag{18}
$$


回头看它的2个组成部分：

$$
\delta\mathbf x=
\underbrace{-\mathbf K\mathbf z}
-
\underbrace{
(\mathbf I-\mathbf K\mathbf H)
(\mathbf J^\kappa)^{-1}
(\hat{\mathbf x}_k^\kappa\boxminus\hat{\mathbf x}_k)
}
$$

**第一项：LiDAR 残差带来的修正**

$$
-\mathbf K\mathbf z
$$

这一项源自式 (17) 中的 LiDAR 观测代价对状态修正量求导所产生的部分。

它综合当前点云的几何残差、雅可比矩阵、先验协方差和观测噪声，计算当前状态应该如何调整。

负号来源于：

$$
0\approx\mathbf z+\mathbf H\delta\mathbf x
$$

即希望：

$$
\mathbf H\delta\mathbf x\approx-\mathbf z
$$

**第二项：原始 IMU 先验带来的修正**

$$
-(\mathbf I-\mathbf K\mathbf H)
(\mathbf J^\kappa)^{-1}
(\hat{\mathbf x}_k^\kappa\boxminus\hat{\mathbf x}_k)
$$

这一项来源于式 (17) 中 IMU 先验代价的求导。

其中：

| 组成部分 | 含义 |
| :---: | :--- |
| $\hat{\mathbf x}_k^\kappa\boxminus\hat{\mathbf x}_k$ | 当前状态已经偏离原始 IMU 预测多少 |
| $(\mathbf J^\kappa)^{-1}$ | 将偏差转换到当前迭代的局部误差坐标 |
| $\mathbf I-\mathbf K\mathbf H$ | 根据先验和观测信息，对这部分偏差进行加权 |

它使得每一轮迭代都能考虑原始 IMU 预测提供的约束。

---

# FAST-LIO2更新：
待更新...