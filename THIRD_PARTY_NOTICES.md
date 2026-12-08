# Third-party acknowledgments

Projects 1 and 2 include components from the following open-source projects.

## MuSHR simulator

The bundled MuSHR vehicle model, scene configuration, and mesh assets are derived from the [original MuSHR simulator](https://github.com/prl-mushr/mushr_mujoco_ros). The original BSD-3-Clause license notice is retained in the [bundled MuSHR license](src/mushr_projects/_vendor/mushr/LICENSE.md).

## MPC implementation

The project bundles CVXPY-based MPC code, trajectory utilities, and configuration files from [Marcello Carfagno's `mpc_python` project](https://github.com/mcarfagno/mpc_python). The [bundled MIT license](src/mushr_projects/_vendor/mpc_python/LICENSE) is retained alongside the source.

## PythonRobotics references

The local Pure Pursuit and Bézier path implementations draw on algorithms demonstrated in [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics): [Pure Pursuit](https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathTracking/pure_pursuit/pure_pursuit.py) and [Bézier path planning](https://github.com/AtsushiSakai/PythonRobotics/blob/master/PathPlanning/BezierPath/bezier_path.py).

The applicable PythonRobotics MIT license text is reproduced below.

## Licensing of this repository

The original project code has not been assigned a public license. The third-party licenses identified here apply to their respective components; they do not establish a license for the repository as a whole.

## PythonRobotics MIT license

The MIT License (MIT)

Copyright (c) 2016 - now Atsushi Sakai and other contributors:
https://github.com/AtsushiSakai/PythonRobotics/contributors

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
