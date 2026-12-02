#pragma once
#include "backend/Header.h"

class LidarProcessor
{
public:
    double blind = 0.0;

    void filter_livox(const PointCloudType::Ptr &points, PointCloudType::Ptr &output) const
    {
        output->clear();
        output->reserve(points->size());
        for (size_t i = 1; i < points->size(); ++i)
        {
            const auto &point = points->points[i];
            const double range_sq = pointDistanceSquare(point);
            if (pointDistanceSquare(point, points->points[i - 1]) > 1e-7 &&
                range_sq > blind * blind)
                output->push_back(point);
        }
    }
};
