#pragma once
#include "PointImage.hpp"

class RangeImageHalf : public PointImage
{
public:
    void set_rigidMatrix(RigidMatrix rt);
};

class RangeImage : public PointImage
{
public:
    void set_rigidMatrix(RigidMatrix rt);
    RangeImage& operator=(const PointImage& ptImg);
    operator PointImage() const;
};

void PointImage_convert_to_RangeImageHalf(const PointImage& pPointImg, RangeImageHalf& pRangeImg);

void PointImage_convert_to_RangeImage(const PointImage& pPointImg, RangeImage& pRangeImg);
