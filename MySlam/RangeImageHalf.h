#pragma once
#include "PointImage.hpp"

class RangeImageHalf : public PointImage
{
public:
    void set_rigidMatrix(RigidMatrix rt);
};
