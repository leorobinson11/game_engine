#pragma once
#include "geometry.hpp"

// base shape class
class Shape
{
    protected:
        Vect2D pos;
        double angle;

    public:
        virtual ~Shape() = default;
        virtual void render(SDL_Renderer* renderer) const = 0;
        virtual std::tuple<double, double> project(const Vect2D axis_normal) const = 0;
        virtual void translate(const Vect2D& v) = 0;
        virtual void rotate(const Vect2D& p, double angle) = 0;

        Vect2D get_pos() const;
        double get_angle() const;
};