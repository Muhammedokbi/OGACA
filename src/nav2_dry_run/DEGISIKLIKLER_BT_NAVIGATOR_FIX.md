# BT Navigator aktivasyon düzeltmesi

`navigate_through_poses` navigator kaldırıldı.

Sebep:
- BackUp behavior forward-only sistem için behavior_server'dan kaldırılmıştı.
- ROS 2 Jazzy'nin varsayılan NavigateThroughPoses behavior tree'si hâlâ
  `backup` action server bekliyor.
- Bu yüzden bt_navigator ACTIVE olamıyor ve lifecycle_manager tüm Nav2
  bringup'ını abort ediyordu.
- Auto avoidance bu durumda sürekli `NAV2 NOT READY` kalıyordu.

Bu projede kaçış sistemi NavigateToPose kullandığı için yalnız:
    navigators:
      - navigate_to_pose
bırakıldı.

Custom `navigate_to_pose_stable.xml` BackUp kullanmıyor.
