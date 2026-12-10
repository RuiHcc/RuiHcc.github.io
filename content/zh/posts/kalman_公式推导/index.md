---
title: "数学基础：卡尔曼公式推导"
date: 2026-12-10
draft: false
summary: ""
tags:
  - Robotics
  - SLAM
  - Math
categories:
  - Robotics
---

# 卡尔曼公式推导
reference：

完整推导见[卡尔曼公式推导](..\kalman_公式推导\index.md)。
https://zhuanlan.zhihu.com/p/48876718
### **黄金五条公式：** 预测 and 更新
![卡尔曼公式](images\卡尔曼黄金五条公式.jpg)


### **推导过程：**
首先假设一离散线性系统的模型如下, 状态方程和观测方程：
$$
\begin{align*}
x_k &= A x_{k-1} + B u_k + w_{k-1} \tag{1}\\
z_k &= H x_k + v_k \tag{2}
\end{align*}
$$
末尾两个变量$w_{k-1}$ and $v_k$分别为过程噪声和测量噪声，均服从高斯分布，协方差分别为Q、R

然后，定义系统状态的三种表示：

- $x_k$ 表示状态的真实值。
- $\tilde{x}_k^-$ 表示状态的预测值，也称**先验状态估计值**（a priori state estimate）。
- $\tilde{x}_k$ 表示状态的最优估计值，也称**后验状态估计值**（a posteriori state estimate）。

**先验估计**由状态预测得到
$$
\tilde{x}_k^- = A*\tilde{x}_{k-1} + B*u_k \tag{3}
$$

**后验估计**由状态更新方程得到
$$
\tilde{x}_k = \tilde{x}_k^- + K(z_k-H*\tilde{x}_k^-) \tag{4}
$$
其中的$K$ 就是卡尔曼增益

---

定义误差：
$$
\begin{align*}
\text{先验状态误差：}e_k^- = x_k - \tilde{x}_k^- \tag{5} \\
\text{后验状态误差：}e_k = x_k - \tilde{x}_k \tag{6} \\
\text{真值与预测值之间的协方差：}P_k^- = E[e_k^- * {e_k^-}^T] \tag{7} \\
\text{真值与最优估计值之间的协方差：}P_k = E[e_k * {e_k}^T] \tag{8}
\end{align*}
$$

由方程2、4可以推得：

$$
\begin{align*}
\tilde{x}_k = \tilde{x}_k^- + K(H x_k + v_k-H*\tilde{x}_k^-) \tag{9} \\
\tilde{x}_k = \tilde{x}_k^- + KH x_k -KH*\tilde{x}_k^- + Kv_k\tag{10}
\end{align*}
$$

左右两侧减去真值 $x_k$ 变换后

$$
\tilde{x}_k -x_k= \tilde{x}_k^- - x_k + KH (x_k -\tilde{x}_k^-) + Kv_k 
\tag{11}
$$

联立方程5、6之后：

$$
e_k = (I- KH)*e_k^- - K*v_k 
\tag{12}
$$

进而推导后验状态误差 的协方差$P_k$ 为：
$$
P_k = E[e_k * {e_k}^T] = (I-KH)P_k^-(I-KH)^\top + KRK^\top
\tag{13} 
$$
展开：
$$
P_k = P_k^- - KHP_k^- -P_k^-H^TK^T + K(HP_k^-H^T+R)K^T
\tag{14}
$$

卡尔曼增益 $K$ 的目标是让**后验误差**的均方值最小。由式（8），这个目标等于后验误差协方差的迹。展开式（14）可得

$$
\begin{aligned}
J(K) &= \mathbb{E}\!\left[\|e_k\|_2^2\right]
       = \operatorname{tr}(P_k) \\
     &= \operatorname{tr}(P_k^-)-2\operatorname{tr}(KHP_k^-) \\
     &\quad + \operatorname{tr}\!\left[K(HP_k^-H^\top+R)K^\top\right].
\end{aligned}
\tag{15}
$$

对标量目标 $J(K)$ 关于增益矩阵 $K$ 求梯度，并令梯度为零。
$$
\frac{\partial J}{\partial K}
= -2P_k^-H^\top + 2K(HP_k^-H^\top+R)
= 0.
\tag{16}
$$
当新息协方差 $HP_k^-H^\top+R$ 正定时，解得使均方误差**最小的卡尔曼增益**。

$$
K = P_k^-H^\top(HP_k^-H^\top+R)^{-1}.
\tag{17}
$$

展开式（14），再用式（17）给出的 $K(HP_k^-H^\top+R)=P_k^-H^\top$ 消去相应项，得到

$$
P_k = (I-KH)P_k^-.
\tag{18}
$$


将式（1）和式（3）的时间步推进到 $k+1$，再代入式（5）。按前文的下标约定，从 $k$ 到 $k+1$ 这一步使用的输入为 $u_{k+1}$。

$$
\begin{aligned}
e_{k+1}^- &= x_{k+1}-\tilde{x}_{k+1}^- \\
           &= (A x_k+B u_{k+1}+w_k)-(A\tilde{x}_k+B u_{k+1}) \\
           &= A(x_k-\tilde{x}_k)+w_k \\
           &= A e_k+w_k.
\end{aligned}
$$

由式（7），将上面的先验误差递推式代入 $k+1$ 时刻的预测误差协方差定义，得到

$$
\begin{aligned}
P_{k+1}^- &= \mathbb{E}\!\left[e_{k+1}^-(e_{k+1}^-)^\top\right] \\
          &= \mathbb{E}\!\left[(Ae_k+w_k)(Ae_k+w_k)^\top\right].
\end{aligned}
\tag{19}
$$

$$
P_{k+1}^- = \mathbb{E}\!\left[(Ae_k)(Ae_k)^\top\right] + \mathbb{E}\!\left[w_k w_k^\top\right].
\tag{20}
$$

由于 $A$ 是已知矩阵，可以移到期望之外。由式（8），$\mathbb{E}[e_k e_k^\top]=P_k$，而零均值过程噪声满足 $\mathbb{E}[w_k w_k^\top]=Q$。代入式（20），得到**黄金第五条**。

$$
P_{k+1}^- = A P_k A^\top + Q.
\tag{21}
$$

其中 $A P_k A^\top$ 是从第 $k$ 步后验估计传到下一步的误差协方差，$Q$ 是这一步状态转移新增的过程噪声协方差。二者相加得到第 $k+1$ 步观测更新前的预测误差协方差。
