# Event constants
uint8 EVENT_ADD=1
uint8 EVENT_REMOVE=2
uint8 EVENT_GET_ALL=3

# Message type constants
uint8 MESSAGE_TYPE_UNKNOWN=0
uint8 MESSAGE_TYPE_INFO=1
uint8 MESSAGE_TYPE_STATE=2
uint8 MESSAGE_TYPE_EVENT=4
uint8 MESSAGE_TYPE_QUITT=5

string controller_hostname
string robot_name
string module_name
string message_text
int32 message_number
uint8 message_type
uint8 event_type
builtin_interfaces/Time source_stamp
