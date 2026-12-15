#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import rospy
import actionlib
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType

#### USER-EDIT AREA ####

import threading

#### -------------- ####



# Optional IF examples. Uncomment only what your program uses.
# from std_msgs.msg import Time
# from platform_msgs.msg import UserNodeStatus
# from sensor_msgs.msg import Image
from ib2_msgs.msg import Navigation


class UserTemplate:

    def __init__(self):

        rospy.init_node('krpc_user')

        # Action client
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        # Service client
        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        # Subscriber
        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)  # DO NOT REMOVE THIS LINE

        # Optional subscriber examples.
        # /sensor_fusion/navigation provides the current Int-Ball2 pose, velocity and acceleration.
        # self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_nav)
        
        ########################################### USER-EDIT-AREA

        self.__subscriber_nav = rospy.Subscriber('/sensor_fusion/navigation', Navigation, self.__callback_navigation)
        self.default_target = {
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
        }

        self.navigation_state = {
            'position': None,
            'quaternion': None,
        };

        self.navigation_lock = threading.Lock()
        self.navigation_ready = threading.Event()

        ###########################################

        # /camera_main/image_raw provides the main camera image.
        # self.__subscriber_camera = rospy.Subscriber('/camera_main/image_raw', Image, self.__callback_camera_image)

        # Service server
        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing) # DO NOT REMOVE THIS LINE

        self.__started = False
        self.__action_active = False
        rospy.set_param('/ib2_user/ready', True) # DO NOT REMOVE THIS LINE

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')
        res = self.__mission_start()
        rospy.loginfo('mission_start result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    def __notify_checkpoint_passed(self, checkpoint_id):
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)
        while not rospy.is_shutdown():
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.2)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __callback_navigation(self, data): #New function
        position = data.pose.pose.position
        orientation = data.pose.pose.orientation

        with self.navigation_lock:
            self.navigation_state['position'] = [position.x, position.y, position.z]
            self.navigation_state['quaternion'] = [orientation.x, orientation.y, orientation.z, orientation.w]

            current_position = self.navigation_state['position'][:]
            current_quaternion = self.navigation_state['quaternion'][:]

        """rospy.loginfo('[POSITION] current pose: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            *current_position,
            *current_quaternion
        )"""

        self.navigation_ready.set()

    def __chose_next_target(self, checkpoints): #New function

        if not checkpoints:
            rospy.logwarn('No checkpoints found in payload')
            return None

        pos, ori = self.__retrieve_state()
        if pos == None or ori == None:
            return None

        dist = []
        for checkpoint in checkpoints:
            
            c_pos = checkpoint['position']
            c_ori = checkpoint['quaternion']

            x_dif = (pos[0] - c_pos[0]) ** 2
            y_dif = (pos[1] - c_pos[1]) ** 2
            z_dif = (pos[2] - c_pos[2]) ** 2

            dist.append(
                x_dif + y_dif + z_dif
            ) #awesome sauce na math

        return checkpoints.pop(
            min(range(len(dist)), key=dist.__getitem__)
        )

    def __resolve_all_targets(self): #New function replacing the old one where it just takes everything

        valid_checkpoints = []
        
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        
        if not res.success:
            return valid_checkpoints

        # this is the payload -> json.loads(res.message)
        try:

            payload = json.loads(res.message)
            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))

        except Exception as e:
            rospy.logerr("[B#$LS%@T DATA] Failed to parse checkpoints... %s, %s", e, res.message)
            return valid_checkpoints
        
        for checkpoint in checkpoints:

            try:
                if (
                    not isinstance(checkpoint, dict)
                    or self.__get_checkpoint_id(checkpoint) is None
                    or not isinstance(checkpoint.get('position'), list)
                    or not len(checkpoint['position']) >= 3
                ):
                    rospy.logwarn("[B#$LS%@T DATA] There is sum bs in the data??? check this out ya'll .  %s  .", checkpoint)
                    continue
                
                position = checkpoint.get('position')
                quaternion = self.default_target['quaternion']
                attitude = checkpoint.get('attitude')
                if isinstance(attitude, dict):
                    attitude_quaternion = attitude.get('quaternion')
                    if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                        quaternion = attitude_quaternion

                valid_checkpoints.append({
                    "checkpoint_id" : self.__get_checkpoint_id(checkpoint),

                    "position" : [
                        float(position[0]), 
                        float(position[1]), 
                        float(position[2])
                    ],

                    "quaternion" : [
                        float(quaternion[0]), 
                        float(quaternion[1]), 
                        float(quaternion[2]), 
                        float(quaternion[3])
                    ],
                })
                
            except Exception as e:
                rospy.logwarn('[B#$LS%@T DATA] Failed to parse %s, payload: %s', e, checkpoint)
                
        if not valid_checkpoints:
            rospy.logwarn('[B#$LS%@T DATA] No checkpoints with valid positions')

        return valid_checkpoints

    def __retrieve_state() -> tuple[float, ...], tuple[float, ...]:
        
        with self.navigation_lock:
            position = self.navigation_state['position'][:]
            orientation = self.navigation_state['orientation'][:]

        return position, orientation

    def stamp_position(position : tuple[float, ...], orientation : tuple[float, ...]) -> PoseStamped:
        
        target = PoseStamped()

        target.pose.position.x = pos[0]
        target.pose.position.y = pos[1]
        target.pose.position.z = pos[2]

        target.pose.orientation.x = ori[0]
        target.pose.orientation.y = ori[1]
        target.pose.orientation.z = ori[2]
        target.pose.orientation.w = ori[3]

        return target

    def __move_to_checkpoint(self, position : tuple[float, ...], orientation : tuple[float, ...]) -> bool:

        target = self.__stamp_position(position, orientation)

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)

        try: 
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.1)):
                    result = self.__command.get_result()
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS

            if rospy.is_shutdown():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')

            return False
        finally:
            self.__action_active = False

    def __larp_to_checkpoint(self, checkpoint_target, detail=50):

        def normalize_quaternion(q : tuple[float, ...]) -> tuple[float, ...]:
            _absolute = math.sqrt(
                q[0] ** 2 + 
                q[1] ** 2 + 
                q[2] ** 2 + 
                q[3] ** 2
            )

            if _absolute == 0:
                rospy.logerr("QUATERNION IS B#$LS%@T")
                return None

            return (
                q[0] / _absolute,
                q[1] / _absolute,
                q[2] / _absolute,
                q[3] / _absolute,
            )

        def lerp(p0 : tuple[float, ...], p1 : tuple[float, ...], t : float) -> tuple[float, ...]:
            
            return (
                p0[0] + t * (p1[0] - p0[0]),
                p0[1] + t * (p1[1] - p0[1]),
                p0[2] + t * (p1[2] - p0[2])
            )

        def slerp(q0 : tuple[float, ...], q1 : tuple[float, ...], t : float) -> tuple[float, ...]:
            
            """
                MAKE TO IMPLEMENT EDGE CASES FOR IF OMEGA IS NEAR 0 BECAUSE YOU CAN'T DIVIDE BY 0
            """

            q0 = normalize_quaternion(q0)
            q1 = normalize_quaternion(q1)
            if q0 is None or q1 is None:
                rospy.logerr("quaternion normalization failed... ")
                raise Exception("Quaternion normalization failed...")

            omega = math.acos(max(-1, min(1, 
                q0[0] * q1[0] +
                q0[1] * q1[1] +
                q0[2] * q1[2] +
                q0[3] * q1[3]
            )))

            a = math.sin((1 - t) * omega) / math.sin(omega)
            b = math.sin(t * omega) / math.sin(omega)

            return (
                q0[0] * a + q1[0] * b,
                q0[1] * a + q1[1] * b,
                q0[2] * a + q1[2] * b,
                q0[3] * a + q1[3] * b,
            )

        chk_pos, chk_ori = checkpoint_target['position'], checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            *chk_pos,
            *chk_ori,
        )

        try:
            ini_pos, ini_ori = self.__retrieve_state()
            if ini_pos is None or ini_ori is None:
                rospy.logwarn("Position and Quaternion are unavailable, using back-up")
                raise Exception("POSITION AND QUATERNION UNAVAILABLE...")

            for x in range(detail):
                
                t = max(0, min(1, (x + 1) / detail))
                if self.__move_to_checkpoint(
                    lerp(ini_pos, chk_pos, t),
                    slerp(ini_ori, chk_ori, t)
                ):
                    rospy.loginfo("movement success!!!")
                else:
                    rospy.logwarn("movement failed...")
                    raise Exception("I hate my life.")

        except Exception as e:
            
            rospy.logwarn("falling back to default move behavior: %s", e)
            if not self.__move_to_checkpoint(chk_pos, chk_ori):
                rospy.logerr("something is seriously wrong, terminating mission...")
                #then code and shi to terminate i'll handle this later
        
    def __run_user_flow(self, msg):
        try:
            if not self.__notify_mission_start():
                return

            # USER EDIT AREA: define route planning and game-specific flow here.
            # ***********************************************

            def run_mission():

                if not self.navigation_ready.wait(timeout=10.0):
                    rospy.logerr('[B#$LS%@T DATA] Failed to receive navigation data within 10 seconds.')
                    return
                    
                checkpoints = self.__resolve_all_targets()
                checkpoint_target = self.__chose_next_target(checkpoints)

                while checkpoint_target is not None:

                    if not self.__move_to_checkpoint(checkpoint_target):
                        return

                    if not self.__notify_checkpoint_passed(checkpoint_target['checkpoint_id']):
                        return

                    checkpoint_target = self.__chose_next_target(checkpoints)
            
            run_mission()
            # ***********************************************

            if not rospy.is_shutdown():
                self.__notify_mission_finished()
        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)

    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    # Optional subscriber callback examples.
    # def __callback_nav(self, data):
    #     position = data.pose.pose.position
    #     orientation = data.pose.pose.orientation
    #     rospy.loginfo('current pose: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
    #                   position.x, position.y, position.z,
    #                   orientation.x, orientation.y, orientation.z, orientation.w)
    #
    # def __callback_camera_image(self, data):
    #     rospy.loginfo('camera image: width=%d height=%d encoding=%s',
    #                   data.width, data.height, data.encoding)

    def __stop_processing(self, request):
        try:
            if self.__action_active:
                self.__command.cancel_goal()
            rospy.loginfo('finish processing')
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
