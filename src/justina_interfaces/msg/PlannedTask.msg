# One Task of a plan produced by Interpret.
string task                          # name in the TaskCatalog, e.g. BringObject
diagnostic_msgs/KeyValue[] args      # argument name -> knowledge base id
uint32 command_id                    # groups the Tasks of one GPSR command
