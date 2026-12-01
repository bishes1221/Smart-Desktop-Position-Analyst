# Development-Only Logic and Dashboard Test Mechanism

This mechanism uses deterministic C++ assertions and static dashboard JavaScript syntax checking. It does not connect to sensors or present simulated readings as live device data.

Normal firmware builds contain no simulation mode. Test inputs in `posture_logic_test.cpp` are compiled only as a host-side test executable.
