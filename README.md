# mavros_monitor_ws

## orb_scale_body_local.py

**Первый** `/uav1/orb_local_pose`:
- `orb_ref` = (x₀, y₀, z₀)
- `alpha` = `compass_hdg` (градусы → радианы), **больше не меняется**

**Каждый** кадр ORB:
```text
scale = rel_alt / depth_mean
x = (orb_x - x₀) * scale
y = (orb_y - y₀) * scale
```

**`/uav1/position_body_local`:** x, y, z = rel_alt (вверх)

**`/uav1/position_ned_local`:**
```text
x_ned = x*cos(alpha) + y*sin(alpha)
y_ned = x*sin(alpha) - y*cos(alpha)
z_ned = -rel_alt
```

Запуск:
```bash
export ROS_DOMAIN_ID=118
# MAVROS + ORB + depth_mean (visible_landmarks_center_filter_viz.py)
python3 ~/mavros_monitor_ws/src/mavros_monitor/mavros_monitor/orb_scale_body_local.py
```

Другие скрипты: `local_position_echo`, `local_position_ned_echo`, `visible_landmarks` — см. историю в репозитории.
