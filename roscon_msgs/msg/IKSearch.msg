geometry_msgs/PoseStamped target
# ipopt: current + 16 predefined seeds; learned: trained MDN proposals.
string method
# fcl, spheres, or sdf; fixed for the lifetime of this search.
string collision_backend
uint32 candidates
uint32 random_seed
