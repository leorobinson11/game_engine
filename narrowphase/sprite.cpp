#include "sprite.hpp"

Sprite::Sprite() : shape(nullptr), pos(), vel(), angle(0.0), angvel(0.0), grounded(false), invmass(0.0), invinertia(0.0) {}

Sprite::Sprite(Shape* shape, Vect2D pos, double invmass, double invinertia) : shape(shape), pos(pos), invmass(invmass), invinertia(invinertia) {}

void Sprite::translate(const Vect2D& dr)
{
    this->pos += dr;
    this->shape->translate(dr);
}

void Sprite::rotate(const Vect2D p, double theta)
{
    this->angle += theta;
    this->shape->rotate(p, theta);
}

void Sprite::update() 
{
    /*
    if (this->invmass != 0.0) // change to better solution
    {
        this->vel.y += 1; 
        if (this->vel.norm() > 1) this->translate(this->vel);
        this->rotate(this->pos, this->angvel);
    }
    */
    this->vel.y += 1; 
    if (this->vel.norm() > 1) this->translate(this->vel);
    this->rotate(this->pos, this->angvel);
    
};

void Sprite::clamp() 
{
    this->angvel *= 0.9;

    const double angleSnapThreshold = 0.05; 
    const double velThreshold = 1; 
    const double angvelThreshold = 0.1;

    if (this->vel.norm() < velThreshold && std::abs(this->angvel) < angvelThreshold) {
        double mod = std::fmod(this->angle, M_PI_2);
        if (std::abs(mod) < angleSnapThreshold || std::abs(mod - M_PI_2) < angleSnapThreshold) {
            this->rotate(this->pos, -mod);
            this->angvel = 0.0;
        }
    }

    const double max_angvel = 5.0; 
    if (this->angvel >  max_angvel) this->angvel =  max_angvel;
    if (this->angvel < -max_angvel) this->angvel = -max_angvel;

    const double max_linvel = 15.0;
    if (this->vel.norm() > max_linvel) this->vel =  (max_linvel/this->vel.norm())*this->vel;
    if (this->vel.norm() < -max_linvel) this->vel =  -(max_linvel/this->vel.norm())*this->vel;;


    if (std::abs(this->vel.x) < 1) this->vel.x = 0.0;
    if (std::abs(this->vel.y) < 1) this->vel.y = 0.0;

};

Shape* Sprite::get_shape() const { return this->shape; }

Vect2D Sprite::get_vel() const { return this->vel; }

double Sprite::get_angvel() const { return this->angvel; }