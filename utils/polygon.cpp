#include "polygon.hpp"

Polygon::Polygon(Vect2D pos) : pos(pos), angle(0.0) {}

Polygon::Polygon(std::vector<Vect2D >& verticies)
{
    Vect2D center;
    int n = verticies.size();
    Vect2D from, to;
    for (int i=0; i<n; i++)
    {      
        to = verticies[i];
        from = (i+1 < n) ? verticies[i+1] : verticies[0];
        this->segments.push_back(new Segment(from, to));
        center += 0.5 * (from + to);
    }
    center = (1.0/n)*center;

    this->pos = center;
}

Polygon::~Polygon()
{
    for (Segment* s: this->segments) delete s;
}

std::vector<Segment *> Polygon::get_segments() const
{
    return this->segments;
}

Vect2D  Polygon::get_pos() const
{
    return this->pos;
}

void Polygon::render(SDL_Renderer* renderer) const
{
    for (const Segment* s: this->segments ){ 
        s->render(renderer);

        // drawing normal
        Vect2D c = 0.5*(s->b + s->a);
        Vect2D cn = (c + 5*s->normal());
        SDL_RenderDrawLine(renderer, c.x, c.y, cn.x, cn.y);
    }

    // drawing center
    int pointSize = 6;
    SDL_Rect center = {
        static_cast<int>(this->pos.x - pointSize/2),
        static_cast<int>(this->pos.y - pointSize/2),
        pointSize,
        pointSize
    };
    SDL_RenderFillRect(renderer, &center);

}

void Polygon::translate(const Vect2D& v)
{
    for (Segment* s: this->segments) s->shift(v);
    this->pos += v;
}

void Polygon::rotate(const Vect2D& p, double theta)
{
    for (Segment* s: this->segments) s->rotate(p, theta);
    this->pos.rotate(p, theta);
    this->angle += theta;
};

std::tuple<double, double> Polygon::project(const Vect2D axis_normal) const
{
    // projecting polygon onto axis normal 
    double start = this->segments[0]->a * axis_normal;
    double end = start;
    double p;
    for (const Segment* s: this->segments)
    {
        p = s->a * axis_normal;
        if (p < start) start = p;
        if (p > end) end = p;
    }    

    return std::tuple<double, double>(start, end);
}

Colision_data Polygon::overlap(const Polygon* other) const
{
    // using seperating axis theorem for convex polygons to return minimum vector required to sperated
    // the unit normals of both edges are used to test for intersection
    Colision_data res;
    Vect2D t; // translation vector
    double intersection;
    
    std::tuple<double, double> interval1, interval2;
    for (Segment* s: this->segments)  
    {
        Vect2D normal = s->normal();
        // verticies in clockwise order
        interval1 = this->project(normal);
        interval2 = other->project(normal);
        intersection = interval_overlap(interval1, interval2);
        // seperating axis found - dont overlap => return zero Vector
        if (intersection < 0.0) return res;
        else if (res.depth == -1 || (res.depth > intersection)) 
        {
            res.depth = intersection;
            res.normal = normal;
        }
    }

    for (Segment* s: other->segments)  
    {
        Vect2D normal = s->normal();
        // verticies in clockwise order
        interval1 = this->project(normal);
        interval2 = other->project(normal);
        intersection = interval_overlap(interval1, interval2);
        // seperating axis found - dont overlap => return zero vector
        if (intersection < 0.0) return res;
        else if (res.depth == -1 || res.depth > intersection) 
        {
            res.depth = intersection;
            res.normal = normal;
        }
    }

    // setting the sign correctly so that the vector seperates
    Vect2D r = other->pos - this->pos;
    if (r * res.normal > 0.0) res.normal = -1 * res.normal;
    // returning the collision data
    res.coliding = true;


    // calculate the points of intersection
    res.points = this->intersection(other);
    return res;
};

std::vector<Colision_data > Polygon::overlaps(std::vector<Polygon* >& polygons)
{
    std::vector<Colision_data > valid_colisions;
    Colision_data data;
    for (const Polygon* p: polygons)
    {
        if (this != p)
        {
            data = this->overlap(p);
            if (data.coliding) valid_colisions.push_back(data);
        }
            
    }
    return valid_colisions;
};

std::vector<Vect2D > Polygon::intersection(const Polygon* other) const
{

    // ineficient change to line sweep algorithm 
    std::vector<Vect2D > intersections;
    for (const Segment* s: this->segments)
    {
        for (const Segment* f: other->segments)
        {
            if (s->intersects(f)) 
            {
                intersections.push_back(s->intersection(f));
            }
                
        }
    }

    return intersections;
}

// Constructors for specific classes
Square::Square(Vect2D pos, int halfwidth) : Polygon(pos), halfwidth(halfwidth)
{
    // corners 
    Vect2D a(this->pos.x - this->halfwidth, this->pos.y - this->halfwidth);
    Vect2D b(this->pos.x + this->halfwidth, this->pos.y - this->halfwidth);
    Vect2D c(this->pos.x + this->halfwidth, this->pos.y + this->halfwidth);
    Vect2D d(this->pos.x - this->halfwidth, this->pos.y + this->halfwidth);

    // top - right - bottom - right
    this->segments.push_back(new Segment(a, b));
    this->segments.push_back(new Segment(b, c));
    this->segments.push_back(new Segment(c, d));
    this->segments.push_back(new Segment(d, a));
}


Rect::Rect(Vect2D pos, int halfwidth, int halfheight) : Polygon(pos), halfwidth(halfwidth), halfheight(halfheight)
{
    Vect2D a(this->pos.x - this->halfwidth, this->pos.y - this->halfheight);
    Vect2D b(this->pos.x + this->halfwidth, this->pos.y - this->halfheight);
    Vect2D c(this->pos.x + this->halfwidth, this->pos.y + this->halfheight);
    Vect2D d(this->pos.x - this->halfwidth, this->pos.y + this->halfheight);

    // top - right - bottom - right
    this->segments.push_back(new Segment(a, b));
    this->segments.push_back(new Segment(b, c));
    this->segments.push_back(new Segment(c, d));
    this->segments.push_back(new Segment(d, a));
}


Triangle::Triangle(Vect2D pos, int opposite, int adjacent, bool reverse) : Polygon(pos), opposite(opposite), adjacent(adjacent)
{
    
    Vect2D a = this->pos;
    Vect2D b(this->pos.x, this->pos.y - this->opposite);
    
    Vect2D c;
    if (reverse) 
    {
        Vect2D c(this->pos.x - this->adjacent, this->pos.y);
        this->segments.push_back(new Segment(a, c));
        this->segments.push_back(new Segment(c, b));
        this->segments.push_back(new Segment(b, a));
    }
    else
    {
        Vect2D  c(this->pos.x + this->adjacent, this->pos.y);

        this->segments.push_back(new Segment(a, b));
        this->segments.push_back(new Segment(b, c));
        this->segments.push_back(new Segment(c, a));
    }
}

