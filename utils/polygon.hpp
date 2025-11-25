#pragma once
#include "geometry.hpp"
#include "shape.hpp"
#include <vector>
#include <tuple>
#include <list>

struct Colision_data
{
    bool coliding = false;
    double depth = -1.0;
    Vect2D normal;
    std::vector<Vect2D> points;
};


// convex polygon
class Polygon : public Shape
{
    protected:
        std::vector<Segment* > segments;
        Vect2D pos;
        double angle;

    public:
        // class specific
        Polygon(Vect2D pos);
        Polygon(std::vector<Vect2D >& verticies);
        virtual ~Polygon();
        std::vector<Segment *> get_segments() const;
        Vect2D get_pos() const;
        
        // overwiden functions
        void render(SDL_Renderer* renderer) const override;
        std::tuple<double, double> project(const Vect2D axis_normal) const override;
        void translate(const Vect2D& v) override;
        void rotate(const Vect2D& p, double angle) override;        

        // this should be moved to collision handler
        Colision_data overlap(const Polygon* other) const;
        std::vector<Colision_data > overlaps(std::vector<Polygon* >& polygons);
        std::vector<Vect2D > intersection(const Polygon* other) const;
};

class Square: public Polygon
{
    protected:
        int halfwidth;
    public:
        Square(Vect2D pos, int halfwidth);

};

class Rect: public Polygon
{
    protected:
        int halfwidth;
        int halfheight;
    public:
        Rect(Vect2D pos, int halfwidth, int halfheight);
};

class Triangle: public Polygon
{
    protected:
        int opposite;
        int adjacent;

    public:
        Triangle(Vect2D pos, int opposite, int adjacent, bool reverse=false);
};