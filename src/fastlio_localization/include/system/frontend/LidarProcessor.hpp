#pragma once
#include "system/Header.h"

class LidarProcessor
{
public:
    double blind = 0.0;
    double detect_range = 1000.0;
    int scan_rate = 10;

    void filter_livox(const PointCloudType::Ptr &points, PointCloudType::Ptr &output) const
    {
        output->clear();
        output->reserve(points->size());
        for (size_t i = 1; i < points->size(); ++i)
        {
            const auto &point = points->points[i];
            const double range_sq = pointDistanceSquare(point);
            if (pointDistanceSquare(point, points->points[i - 1]) > 1e-7 &&
                range_sq > blind * blind && range_sq < detect_range * detect_range)
                output->push_back(point);
        }
    }
};
