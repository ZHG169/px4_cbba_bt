"""一隻狗的 Nav2（2026-11-29，B 模式：真 Nav2＋運動學身體，docs/dog_nav2_b_mode.md）。2026-12-11 起在狗自己的容器（cbba_dogK）跑，和伯宇的狗 BT 同一處（docs/sim_architecture_plan.md；原本在 sim 容器）；
身體（docker/scripts/fake_nav_body.py --nav2，狗在「現實世界」的機體）照舊在 sim，cmd_vel、odom、TF 跨容器。

    ros2 launch /home/ncrl/CBBA_BT/docker/dog/nav2_dog.launch.py ns:=v60 params:=<itest 寫的 nav2_v60.yaml>

只起需要的節點（地圖、禁區遮罩、規劃、控制、恢復動作、bt_navigator），由 lifecycle_manager 自動啟動。TF 用全域的 /tf
（沒有 remap 成 namespaced tf：身體、BT、別的節點都看同一棵樹，frame 名稱帶 <ns>/ 前綴）。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    ns = LaunchConfiguration("ns")
    params = LaunchConfiguration("params")
    common = dict(output="screen", parameters=[params], respawn=False)
    nodes = [
        Node(package="nav2_map_server", executable="map_server", name="map_server", **common),
        Node(package="nav2_map_server", executable="map_server", name="filter_mask_server", **common),
        Node(package="nav2_map_server", executable="costmap_filter_info_server", name="costmap_filter_info_server",
             **common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **common),
        Node(package="nav2_controller", executable="controller_server", name="controller_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             **common),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("ns", description="狗的 namespace（v60、v60_1…，不加斜線）"),
        DeclareLaunchArgument("params", description="這隻狗的參數檔（docker/dog/nav2_dog_params.yaml 換掉 {ns} 等）"),
        GroupAction([PushRosNamespace(ns)] + nodes),
    ])
