# Adele

Adele is an experimental self-balancing two-wheel robot controller.

The project is being developed in Rust. The control core is hardware-independent, `no_std` and integer-only. Hardware integration with the ESP32-S3, Pololu MinIMU-9 v5 (LSM6DS33) and two TMC2209 motor drivers will follow independently qualified steps.

License: **MIT**. See [LICENSE](LICENSE).

**Safety:** This repository is not a qualified autonomous motor controller. Initial development is simulation/host-only. Do not energize motors or attempt free-standing balancing using the foundation alone.

See the initial ADR and control-core design in the first development pull request.
