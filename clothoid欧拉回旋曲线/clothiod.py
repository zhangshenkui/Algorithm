import numpy as np
import matplotlib.pyplot as plt

plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei']
plt.rcParams['axes.unicode_minus'] = False


def clothoid_single(L, k0, alpha, ds=0.05):
    """单段Clothoid数值积分，起点原点、初始航向0"""
    s = np.arange(0, L + ds, ds)
    kappa = k0 + alpha * s
    theta = k0 * s + 0.5 * alpha * s ** 2

    x = np.zeros_like(s)
    y = np.zeros_like(s)

    for i in range(1, len(s)):
        ds_i = s[i] - s[i - 1]
        theta_mid = (theta[i - 1] + theta[i]) / 2
        x[i] = x[i - 1] + np.cos(theta_mid) * ds_i
        y[i] = y[i - 1] + np.sin(theta_mid) * ds_i

    return x, y, theta, kappa


def double_clothoid_asym(dtheta, L_total, ratio=1, ds=0.05):
    """
    局部坐标系非对称双段Clothoid
    起点(0,0)，航向0，曲率0；终点曲率0，总转向角dtheta
    ratio = L1/L2  第一段弧长/第二段弧长
    """
    L2 = L_total / (1 + ratio)
    L1 = L_total - L2

    k_max = 2 * abs(dtheta) / L_total  # 由总转向角推导最大曲率
    sign = 1 if dtheta >= 0 else -1

    # 第一段：0 → k_max
    alpha1 = sign * k_max / L1
    x1, y1, th1, k1 = clothoid_single(L1, 0, alpha1, ds)

    # 第二段：k_max → 0
    alpha2 = -sign * k_max / L2
    x2, y2, th2, k2 = clothoid_single(L2, k1[-1], alpha2, ds)
    x2 += x1[-1]
    y2 += y1[-1]

    # 拼接
    x_all = np.concatenate([x1[:-1], x2])
    y_all = np.concatenate([y1[:-1], y2])
    th_all = np.concatenate([th1[:-1], th2])
    k_all = np.concatenate([k1[:-1], k2])

    chord_len = np.hypot(x_all[-1], y_all[-1])
    return x_all, y_all, th_all, k_all, chord_len


def double_clothoid_g2_asym(xA, yA, thetaA, xB, yB, thetaB, ratio=1.0, ds=0.05, max_iter=200, tol=1e-6):
    """
    两点位姿精确对齐的非对称双段Clothoid
    ratio = L1/L2，默认1.0为对称双段
    """
    dtheta = thetaB - thetaA
    D = np.hypot(xB - xA, yB - yA)
    phi_AB = np.arctan2(yB - yA, xB - xA)

    # 二分法迭代总弧长，匹配弦长
    L_low = D * 1.0
    L_high = D * 4.0

    for _ in range(max_iter):
        L_mid = (L_low + L_high) / 2
        _, _, _, _, chord = double_clothoid_asym(dtheta, L_mid, ratio, ds)

        if abs(chord - D) < tol * D:
            break
        if chord < D:
            L_low = L_mid
        else:
            L_high = L_mid

    # 生成最终曲线
    x_loc, y_loc, th_loc, k_loc, _ = double_clothoid_asym(dtheta, L_mid, ratio, ds)

    # 刚性变换：旋转对齐AB连线 + 平移到A点
    phi_local = np.arctan2(y_loc[-1], x_loc[-1])
    rot_angle = phi_AB - phi_local
    cos_r, sin_r = np.cos(rot_angle), np.sin(rot_angle)

    x_rot = x_loc * cos_r - y_loc * sin_r
    y_rot = x_loc * sin_r + y_loc * cos_r
    th_rot = th_loc + rot_angle

    x_final = x_rot + xA
    y_final = y_rot + yA

    return x_final, y_final, th_rot, k_loc


# ===================== 测试：拉大距离 + 非对称对比 =====================
if __name__ == "__main__":
    # 拉大坐标距离，曲线形态更清晰
    xA, yA = 0, 0
    thetaA = np.radians(-20)  # A点航向10°

    xB, yB = 40, 10
    thetaB = np.radians(50)  # B点航向50°，总转向40°

    # 对称版本 ratio=1.0
    x_sym, y_sym, th_sym, k_sym = double_clothoid_g2_asym(xA, yA, thetaA, xB, yB, thetaB, ratio=1.0)
    # 非对称版本 ratio=0.3  第一段短、第二段长
    x_asym, y_asym, th_asym, k_asym = double_clothoid_g2_asym(xA, yA, thetaA, xB, yB, thetaB, ratio=0.8)

    plt.figure(figsize=(10, 6))
    # 原折线
    plt.plot([xA, xB], [yA, yB], 'k--', label='原折线', linewidth=1.5)
    # 对称双段
    plt.plot(x_sym, y_sym, 'g-', label='对称双段 (ratio=1)', linewidth=2)
    # 非对称双段
    plt.plot(x_asym, y_asym, 'b-', label='非对称双段 (ratio=0.8)', linewidth=2)
    # 端点标记
    plt.plot(xA, yA, 'bo', markersize=8, label='A点')
    plt.plot(xB, yB, 'ro', markersize=8, label='B点')

    plt.axis('equal')
    plt.grid(True)
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    plt.title('对称 vs 非对称双段Clothoid G2过渡对比')
    plt.legend()
    plt.show()
