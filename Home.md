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







