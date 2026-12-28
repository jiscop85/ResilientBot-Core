# Third-party software

All source code, robot models, figures and films in this repository are original and under the MIT licence. Nothing from others is copied into it. Building and running uses these packages:

| Package | Licence | Used for |
| --- | --- | --- |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | physics and rendering |
| [NumPy](https://numpy.org), [SciPy](https://scipy.org) | BSD-3-Clause | simulation and analysis |
| [Matplotlib](https://matplotlib.org) | Matplotlib licence (BSD-style) | figures |
| [Eigen](https://eigen.tuxfamily.org) | MPL-2.0 | linear algebra in C++ |
| [JSON for Modern C++](https://github.com/nlohmann/json) | MIT | messages in C++ |
| [GoogleTest](https://github.com/google/googletest) | BSD-3-Clause | C++ tests |
| [serde](https://github.com/serde-rs/serde), [serde_json](https://github.com/serde-rs/json) | MIT or Apache-2.0 | messages in Rust |
| [tracing](https://github.com/tokio-rs/tracing), tracing-subscriber | MIT | log output |
| pytest, Ruff | MIT | tests and style |
| cairocffi (BSD-3-Clause), FFmpeg (LGPL/GPL) | | only for making the film |

`runtime-rust/Cargo.lock` fixes the exact versions of all Rust packages.
