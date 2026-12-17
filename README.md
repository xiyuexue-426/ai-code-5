# ai-code-5-
> 我们做的是题目 4：无人车到无人机的跨平台迁移。把无人车的"感知—决策—控制"搬到 PX4 无人机上： > 感知沿用颜色目标检测，决策从平面路径点改成起飞、搜索、对准、下降、降落五段状态机， > 控制从速度指令改成 20 Hz 持续发布的 offboard 位置设定点。 > 实验指标是航点跟踪误差、识别成功率和任务完成率，全部由程序自动写进 CSV，不靠人工记录。  **一句话架构**：`run_sim.sh` 起 PX4+Gazebo → `spawn_target` 放红板 → `gz_image_bridge` 转图像 → `target_detector` 出偏移 → `drone_mission` 算目标点并发 setpoint → MAVROS → PX4。
