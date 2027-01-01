px4_add_module(
	MODULE modules__fault_detector
	MAIN fault_detector
	SRCS
		FaultDetector.cpp
		FaultDetector.hpp
	MODULE_CONFIG
		module.yaml
	)
