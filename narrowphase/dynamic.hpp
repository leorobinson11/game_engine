#pragma once

#include "../utils/polygon.hpp"
#include "../utils/geometry.hpp"
#include <SDL2/SDL.h>
#include <vector>
#include <cmath>

class DynamicRect : public Square
{
    protected:
        bool grounded;
        Vect2D prev;
        double e = 0.3;

        double mass;
        double inertia;
        
        Vect2D vel;
        double angvel;

        Vect2D J;
    
    public:
        DynamicRect(Vect2D pos, int halfwidth, double mass=0.3);
        void update();
        void static_constraints(std::vector<Polygon* >& polygons);
        void dynamic_constraint(DynamicRect* polygon); 
        void dynamic_constrains(std::vector<DynamicRect* >& polygons);
        void pos_correct(std::vector<Polygon* >& polygons);
        void clamp();
};