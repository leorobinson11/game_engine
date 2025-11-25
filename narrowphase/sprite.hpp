#pragma once
#include "../utils/geometry.hpp"
#include "../utils/shape.hpp"

// Sprite containing the information of the dynamcis
class Sprite
{
    protected:
        Shape* shape;

        Vect2D pos;
        Vect2D vel;

        double angle;
        double angvel;

        bool grounded;

        double invmass;
        double invinertia;

        friend class Constraint_handler;
    
    public:
        Sprite();
        Sprite(Shape* shape, Vect2D pos, double invmass=0.0, double invinertia=0.0);
        void translate(const Vect2D& dr);
        void rotate(const Vect2D p, double theta);
        void update();
        void clamp();
        Shape* get_shape() const;
        Vect2D get_vel() const;
        double get_angvel() const;
};