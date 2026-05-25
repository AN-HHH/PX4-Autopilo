px4_add_module(
	MODULE modules__birotor_mocap_estimator
	MAIN birotor_mocap_estimator
	SRCS
		BirotorMocapEstimator.cpp
	DEPENDS
		px4_work_queue
)
