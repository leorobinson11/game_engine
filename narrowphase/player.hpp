#pragma once

#include "../utils/polygon.hpp"
#include "../utils/geometry.hpp"
#include "dynamic.hpp"
#include <SDL2/SDL.h>
#include <vector>
#include <cmath>

class Player : public DynamicRect
{
    public:    
        Player(Vect2D pos, int halfwidth, double mass);
        Vect2D get_vel() const;
        double get_angvel() const;
        void input();
};