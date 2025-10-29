#pragma once
#include "PointImage.hpp"

class RangeImageHalf : public PointImage
{
public:
    void set_rigidMatrix(RigidMatrix rt);
};

void PointImage_convert_to_RangeImageHalf(const PointImage& pPointImg, RangeImageHalf& pRangeImg) {};
