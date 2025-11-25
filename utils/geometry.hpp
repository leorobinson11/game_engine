#pragma once
#include <vector>
#include <iostream>
#include <cmath>
#include <SDL2/SDL.h>

struct Vect2D
{
    double x, y;
    Vect2D();
    Vect2D(double x, double y);

    void operator*=(double s);
    void operator/=(double s);
    void operator+=(const Vect2D& other);
    void operator-=(const Vect2D& other);
    void rotate(const Vect2D p, double angle);
    double norm() const;
    double angle() const;
    Vect2D orthogonal() const;
};

Vect2D operator*(double s, const Vect2D& v);
double operator*(const Vect2D& v, const Vect2D& w);
Vect2D operator/(const Vect2D& v, double s);
Vect2D operator+(const Vect2D& v, const Vect2D& w);
Vect2D operator-(const Vect2D& v, const Vect2D& w);
double operator^(const Vect2D& v, const Vect2D& w);
std::ostream& operator<<(std::ostream& os, const Vect2D& v);


struct Segment
{
    Vect2D a, b;
    Segment(const Vect2D& a, const Vect2D& b);
    double angle() const;
    Vect2D normal() const;
    bool intersects(const Segment* other) const;
    Vect2D intersection(const Segment* other) const;
    void render(SDL_Renderer* renderer) const;
    void shift(const Vect2D& v);
    void rotate(const Vect2D& p, double angle);
};

double interval_overlap(std::tuple<double, double> A, std::tuple<double, double> B);