import time
from moveit.planning import MoveItPy

robot = MoveItPy(node_name="moveit_py")     # config_dict は渡さない
arm = robot.get_planning_component("arm")
time.sleep(2.0)

for name in ["ready", "home"]:
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name=name)
    plan = arm.plan()
    if plan:
        status = robot.execute(plan.trajectory, controllers=[])
        print(name, status.status)
        time.sleep(1.0)                      # 次の計画の前に、Gazebo のアームが止まるのを待つ
