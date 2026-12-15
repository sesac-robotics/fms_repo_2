# 회전(Spin) 없는 Nav2 BT — 바구니 달린 로봇용
Nav2 Jazzy 기본 BT 에서 "막히면 제자리 회전(Spin)" 한 줄만 뺀 것. behavior_server 에서 spin 을 뺀 로봇은 이걸 써야
bt_navigator 가 켜진다 (안 쓰면 `"spin" action server not available` → `Error loading XML file`).

config/param/nav2_basket.yaml 의 bt_navigator → ros__parameters 에 farmmate 폴더 기준 상대 경로로 적는다
(켤 때 make_mate_nav2_params 가 그 로봇의 절대 경로로 바꿈):
    default_nav_to_pose_bt_xml: "bt/navigate_to_pose_nospin.xml"
    default_nav_through_poses_bt_xml: "bt/navigate_through_poses_nospin.xml"
바구니 없는 로봇은 안 써도 된다.
