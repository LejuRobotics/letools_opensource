# CAN poll start in ROS time. Cached publications share feedback_sequence.
std_msgs/Header header
uint32 feedback_sequence

int8 kError = -1                
int8 kUnknown = 0              
int8 kMoving = 1              
int8 kReached = 2            
int8 kGrabbed = 3         
int8 kDropped = 4           # DH 夹爪：物体掉落

int8[] state # 0: left; 1: right
kuavo_msgs/endEffectorData data
