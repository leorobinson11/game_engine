#include "dynamic.hpp"

DynamicRect::DynamicRect(Vect2D pos, int halfwidth, double mass) : Square(pos, halfwidth), vel(), grounded(false),  angvel(0.0), mass(mass) 
{
    this->inertia = mass*halfwidth*halfwidth/3;
}

void DynamicRect::update()
{
    // gravity

    this->vel.y += 1;
    if (this->vel.norm() > 1) this->translate(this->vel);
    this->rotate(this->pos, this->angvel);
}


void DynamicRect::static_constraints(std::vector<Polygon* >& polygons)
{   
    // appling constraints and handling collisions 
    std::vector<Colision_data > data = this->overlaps(polygons);
    Vect2D r, cp, pvel; 
    double j; // impuls

    for (Colision_data col: data)
    {  
        
        // velocity of the colision points
        cp = Vect2D();
        for (const Vect2D& p: col.points) cp += p;
        cp = (1.0 / col.points.size()) * cp; // chosing center as colisionpoint
        r = cp - this->pos;            

        pvel = this->vel + this->angvel * r.orthogonal();

        // calculating impuls
        double cross = (r^col.normal);
        double scale = (1/this->mass) + cross*cross/(this->inertia);
        j = -(1+this->e)*(pvel * col.normal)/scale;

        this->vel = this->vel + (j/this->mass)*col.normal;
        this->angvel = this->angvel + (r^col.normal)*j/this->inertia;
    }
};

void DynamicRect::dynamic_constraint(DynamicRect* other)
{
    Colision_data col = this->overlap(other);
    if (!col.coliding) return;

    // velocity of the colision points
    Vect2D cp;
    for (const Vect2D& p: col.points) cp += p;
    cp = (1.0 / col.points.size()) * cp; // chosing center as colisionpoint

    Vect2D r1 = cp - this->pos;            
    Vect2D pvel1 = this->vel + this->angvel * r1.orthogonal();

    Vect2D r2 = cp - other->pos;
    Vect2D pvel2 = other->vel + other->angvel * r2.orthogonal();

    // relative velocity
    Vect2D vrel = pvel2 - pvel1;

    // calculating impuls
    double cross1 = ((r1 ^ col.normal) * (r1 ^ col.normal)) / this->inertia;
    double cross2 = ((r2 ^ col.normal) * (r2 ^ col.normal)) / other->inertia;
    double scale = (1/this->mass) + (1/other->mass) + cross1 + cross2;
    double j = (1+this->e)*(vrel*col.normal)/scale;

    this->vel = this->vel +( (j/this->mass)*col.normal);
    this->angvel = this->angvel + (r1^col.normal)*j/this->inertia;
}; 

void DynamicRect::dynamic_constrains(std::vector<DynamicRect* >& rects)
{
    for (DynamicRect* other: rects) 
    {
        if (other != this) this->dynamic_constraint(other);
    }
}


void DynamicRect::clamp()
{
    this->angvel *= 0.9;

    const double angleSnapThreshold = 0.05; // rad
    const double velThreshold = 1; // 1/s
    const double angvelThreshold = 0.1; // rad/s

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
}



void DynamicRect::pos_correct(std::vector<Polygon* >& polygons)
{
    // appling constraints and handling collisions 
    std::vector<Colision_data > data = this->overlaps(polygons);
    this->grounded = false;
    Vect2D dpos, r, cp; 
    
    for (Colision_data col: data)
    {  
        // velocity of the colision points
        cp = Vect2D();
        for (const Vect2D& p: col.points) cp += p;
        cp = (1.0 / col.points.size()) * cp; // chosing center as colisionpoint
        r = cp - this->pos;            

        // take projection of translation vector out of force
        if (col.depth > 0.0)
        {   
            // seperating from all coliding polygons
            dpos += col.depth * col.normal;
        }
        // checking if grounded
        if (col.normal.y < -0.7)  this->grounded = true;
    }
    this->translate(dpos);
}
