# HEBI Motor Test — H25-45 Actuator Characterisation


---

## Folder structure

```
hebi_motor_test/
├── hebi-cpp/          ← HEBI C++ SDK (unzip here, never modify)
├── include/           ←  headers (SafetyConfig, SafetyWrapper, Logger, MotorInterface)
├── src/               ←  .cpp implementations
├── tests/             ←  per test (cogging, torque, friction, bandwidth)
├── deploy/            ← main.cpp (run menu, wires tests together)
├── log/data/          ← CSV output (auto-created, timestamped filenames)
├── CMakeLists.txt
└── README.md
```

