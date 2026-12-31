"""Read physical travel with hysteresis. Keys held down generate only one character."""
class Keyboard:
    def __init__(self):
        self.pressed=set()
        self.text=''
    def update(self,positions):
        before=self.text
        for joint,travel in positions.items():
            if not joint.startswith('key_'):
                continue
            key=joint[4:]
            if travel<.0008:
                self.pressed.discard(key)
            if travel<.002 or key in self.pressed:
                continue
            self.pressed.add(key)
            if positions.get('hatch',0)<1.1:
                continue
            if key in ('Back','Del'):
                self.text=self.text[:-1]
            elif len(self.text)<32:
                self.text+=key
        return before!=self.text

if __name__=='__main__':
    import time
    import rclpy
    from std_msgs.msg import String
    from sensor_msgs.msg import JointState
    from gz.msgs10.model_pb2 import Model
    from gz.transport13 import Node
    rclpy.init()
    ros=rclpy.create_node('lander_state')
    joints=ros.create_publisher(JointState,'/lander/joint_states',10)
    output=ros.create_publisher(String,'/lander/typed',10)
    board=Keyboard()
    next_publish=0.
    def read(m):
        global next_publish
        q={j.name:j.axis1.position for j in m.joint}
        if board.update(q):
            print('Lander input',repr(board.text),flush=True)
        if time.monotonic()>=next_publish:
            next_publish=time.monotonic()+.04
            state=JointState(name=list(q),position=list(q.values()))
            state.header.stamp.sec=m.header.stamp.sec
            state.header.stamp.nanosec=m.header.stamp.nsec
            joints.publish(state)
            output.publish(String(data=board.text))
    transport=Node()
    transport.subscribe(Model,'/lander/joints',read)
    try:
        rclpy.spin(ros)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        transport.unsubscribe('/lander/joints')
        ros.destroy_node()
        rclpy.try_shutdown()
