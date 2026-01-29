#pragma once

#ifndef GEOGRAPHIC_HPP
#define GEOGRAPHIC_HPP
#include <tuple>
#include <cmath>
#define earthRadiusM 6371000.0

class Geographic
{
public:
    Geographic() = default;
    ~Geographic() = default;

    static std::tuple<double, double, double> distanceEarth(double lat1, double lon1, double lat2, double lon2)
    {
        double lat1r, lon1r, lat2r, lon2r;
        double delta_latr, delta_lonr;
        double a, c;
        double d, x, y;
        lat1r = deg2rad(lat1);
        lon1r = deg2rad(lon1);
        lat2r = deg2rad(lat2);
        lon2r = deg2rad(lon2);
        delta_latr = lat2r - lat1r;
        delta_lonr = lon2r - lon1r;
        a = sin(delta_latr / 2) * sin(delta_latr / 2) +
            cos(lat1r) * cos(lat2r) *
                sin(delta_lonr / 2) * sin(delta_lonr / 2);
        c = 2 * atan2(sqrt(a), sqrt(1 - a));
        d = earthRadiusM * c;
        x = delta_lonr * cos((lat1r + lat2r) / 2) * earthRadiusM;
        y = delta_latr * earthRadiusM;
        return std::make_tuple(x, y, d);
    }

    static double theta(double lat1, double lon1, double lat2, double lon2)
    {
        double x, y, d, theta_;
        std::tie(x, y, d) = Geographic::distanceEarth(lat1, lon1, lat2, lon2);
        theta_ = atan2(x, y);
        return theta_;
    }

private:
    // This function converts decimal degrees to radians
    static double deg2rad(double deg)
    {
        return (deg * M_PI / 180);
    }

    //  This function converts radians to decimal degrees
    static double rad2deg(double rad)
    {
        return (rad * 180 / M_PI);
    }
};

#endif