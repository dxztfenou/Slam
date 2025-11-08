#include "RangeImageHalf.h"

void RangeImageHalf::set_rigidMatrix(RigidMatrix rt)
{
    return;
}

void RangeImage::set_rigidMatrix(RigidMatrix rt)
{
    return;
}

RangeImage& RangeImage::operator=(const PointImage& ptImg)
{
    return *this;
}

RangeImage::operator PointImage() const
{
    return PointImage();
}

void PointImage_convert_to_RangeImageHalf(const PointImage& pPointImg, RangeImageHalf& pRangeImg)
{
}

void PointImage_convert_to_RangeImage(const PointImage& pPointImg, RangeImage& pRangeImg)
{
}
