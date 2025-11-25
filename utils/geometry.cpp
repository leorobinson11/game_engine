#include "geometry.hpp"


// 2d Vector and basic operations

Vect2D::Vect2D() : x(0.0), y(0.0) {}

Vect2D::Vect2D(double x, double y) : x(x), y(y) {}

void Vect2D::operator*=(double s)
{
    this->x *= s;
    this->y *= s;
}

void Vect2D::operator/=(double s)
{
    this->x /= s;
    this->y /= s;
}

void Vect2D::operator+=(const Vect2D& other)
{
    this->x += other.x;
    this->y += other.y;
}

void Vect2D::operator-=(const Vect2D& other)
{
    this->x -= other.x;
    this->y -= other.y;
}

void Vect2D::rotate(const Vect2D p, double angle)
{
    *(this) -= p;
    double old_x = this->x;
    double old_y = this->y;
    this->x = old_x * std::cos(angle) - old_y * std::sin(angle);
    this->y = old_x * std::sin(angle) + old_y * std::cos(angle);
    *(this) += p;
}

double Vect2D::norm() const
{
    return sqrt(x*x + y*y);
}

double Vect2D::angle() const 
{
    
    return std::atan2(this->y, this->x);
}

Vect2D Vect2D::orthogonal() const
{
    return Vect2D(-this->y, this->x);
};


Vect2D operator*(double s, const Vect2D& v)
{
    return Vect2D(s * v.x, s * v.y);
}

double operator*(const Vect2D& v, const Vect2D& w)
{
    return v.x * w.x + v.y * w.y;
}


Vect2D operator/(const Vect2D& v, double s)
{
    return Vect2D(v.x / s, v.y / s);
}


Vect2D operator+(const Vect2D& v, const Vect2D& w)
{
    return Vect2D(v.x + w.x, v.y + w.y);
}

Vect2D operator-(const Vect2D& v, const Vect2D& w)
{
    return Vect2D(v.x - w.x, v.y - w.y);
}

double operator^(const Vect2D& v, const Vect2D& w) 
{
    return v.x * w.y - v.y * w.x;
}

std::ostream& operator<<(std::ostream& os, const Vect2D& v)
{
    os << "(" << v.x << ", " << v.y << ")";
    return os;
}   

// Rects and segment

Segment::Segment(const Vect2D& a, const Vect2D& b) : a(a), b(b) {}


double Segment::angle() const 
{
    return (this->b - this->a).angle();
}

Vect2D Segment::normal() const 
{
    double theta = this->angle();
    return Vect2D(std::sin(theta), -std::cos(theta));
}


bool on_segment(const Vect2D& p1, const Vect2D& p2, const Vect2D& q)
{
    // check if q lies on segment p1-p2
    return (q.x >= std::min(p1.x, p2.x) &&
            q.x <= std::max(p1.x, p2.x) &&
            q.y >= std::min(p1.y, p2.y) &&
            q.y <= std::max(p1.y, p2.y)
    );
}

int orientation(const Vect2D& p1, const Vect2D& p2, const Vect2D& p3) {
    // checks if point p1,p2,p3 are listed in counterclockwise order (slope p1-p2 < slope p1-p3) or colinier
    int val = (p3.y - p1.y) * (p2.x - p1.x) - (p2.y - p1.y) * (p3.x - p1.x); // = 0 colinear, >0 counter, <0  clockwise
    if (val == 0) return 0;
    return (val > 0) ? 1 : 2;
};

bool Segment::intersects(const Segment* other) const
{ 
    
    int o1 = orientation(this->a, this->b, other->a);
    int o2 = orientation(this->a, this->b, other->b);

    int o3 = orientation(other->a, other->b, this->a);
    int o4 = orientation(other->a, other->b, this->b);

    // if cross
    if (o1 != o2 && o3 != o4) return true;
    return false;

    /*
    
    // if three points co-liniear => check fourth point lies on line 
    if (o1 == 0 && on_segment(this->a, this->b, other->b)) return true;
    if (o2 == 0 && on_segment(this->a, this->b, other->a)) return true;
    if (o3 == 0 && on_segment(other->a, other->b, this->b)) return true;
    if (o4 == 0 && on_segment(other->a, other->b, this->a)) return true;

    return false;
    */
}

Vect2D Segment::intersection(const Segment* other) const
{
    // finding the intersection point
    Vect2D r = this->b - this->a;
    Vect2D s = other->b - other->a;
    double z = (r^s);
    //if (z == 0.0) return this->a; // => return point intersection that is furtherst from the center
    Vect2D d = (other->a - this->a);
    double t = (d^s)/z;
    return this->a + t*r;
};

void Segment::render(SDL_Renderer* renderer) const
{
    SDL_RenderDrawLine(renderer, this->a.x, this->a.y, this->b.x, this->b.y);
};

void Segment::shift(const Vect2D& v)
{
    this->a += v;
    this->b += v;
};

void Segment::rotate(const Vect2D& p, double angle)
{
    this->a.rotate(p, angle);
    this->b.rotate(p, angle);
    if (std::abs(this->a.x - this->b.x) <  1e-10) this->b.x = this->a.x;
    if (std::abs(this->a.y - this->b.y) <  1e-10) this->b.y = this->a.y;
};


double interval_overlap(std::tuple<double, double> A, std::tuple<double, double> B)
{   
    // returns the length of the intersection of two intervals
    double a0, a1, b0, b1;
    std::tie (a0, a1) = A;
    std::tie (b0, b1) = B;

    return std::min(a1, b1) - std::max(a0, b0);
}