# Constants for the action field
uint8 START=1
uint8 STOP=0

# The command to execute (1 to start monitoring, 0 to stop)
uint8 action

# The unique identifier for the pipeline
string target_label

# The ROS 2 topic the Extractor should subscribe to
string topic

# The string reference for the Extractor Factory (e.g., "NormalStochastic_Float64")
string extractor_type