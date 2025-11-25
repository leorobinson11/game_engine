#pragma once

#include "geometry.hpp"
#include "polygon.hpp"
#include "shape.hpp"
#include <cmath>
#include <tuple>
#include <vector>

class Circle : public Shape
{
    private:
        Vect2D pos;
        double angle;
        double radius;

    public:
        Circle(Vect2D pos, double radius);
        void render(SDL_Renderer* renderer) const;

        std::tuple<double, double> project(const Vect2D axis_normal) const;
        Colision_data overlap(Polygon* polygon) const;
        std::vector<Vect2D> intersection(const Polygon* polygon) const;


};