Welcome to the ROVI1E18_FinalProject wiki!

# Robotic Part
## Tracker.cpp

**void getTransformMotions( std::string path)**

Open the file by the given path in parameter and extract the motions to use. The motions will be print on the screen iteratively.
> _path_ : path to the motions file
>
> **Return** : the member variable _TransformMotionsCurrent_ is update with the extract motions from the file.

***
**void superLoop( bool optionStoreTest)**

Compute new Q for each motions of the marker using the pinhole model and the inverse Kinematics.
> _optionScoreTest_ : option to print each dQ
>
> **Return** : the member variable _q_ is update and the _workcell_ too.

***
**rw::math::Jacobian get_Zimage_1points()**

Compute the matrix Zimage from the matrixes Jimage, J and S(q).
> **Return** : the Jacobian matrix containing Zimage.

***
**dq_from_dUV_computation algorithm1( int index)**

Compute dQ for a specific motion.

Algorithm adapted from the Newton-Raphson method
```
Require: x, b = f(x), b, and b∗ = b
  Compute ∆b = b − b
  while norm(∆b) > epsilon do
    Compute J(x)
    Solve J(x)∆x = ∆b
    x := x + ∆x
    Compute b∗ = f(x)
    Compute ∆b = b − b∗
```
> _index_ : id number of the motion
>
> **Return** : the _dq_from_dUV_computation_ struct for the motion

***
**rw::math::Jacobian get_Sq()**

Compute the matrix S(q) from camRbase(q) matrix. Equation based on the Robotic Notes (next to 4.32).
> **Return** : a Jacobian matrix containing S(q)

***
**rw::math::Jacobian get_Jimage()**

Compute the Jimage matrix from the elements (u,v), z and f.
> **Return** : the Jacobian matrix containing Jimage

***
**rw::math::Vector2D<double> get_du_dv(int index)**

This function is used to get the value of a displacement (du,dv) from the coordinate (x,y,z) of a point on the picture in the coordinate frame of the camera. The calculation is based on the pin hole model.

> _index_ : id number of the motion
>
> **Return** : the vector2D containing dUV