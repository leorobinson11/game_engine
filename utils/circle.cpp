#include "circle.hpp"

Circle::Circle(Vect2D pos, double radius) : pos(pos), radius(radius), angle(0.0) {}

void Circle::render(SDL_Renderer* renderer) const
{
    // Midpoint circle algorithm
    int x = radius-1;
    int y = 0;

    int dx = 1;
    int dy = 1;

    int err = dx - radius*2;
    while (x >= y)
    {
        
        SDL_RenderDrawPoint(renderer, pos.x + x, pos.y - y);
        SDL_RenderDrawPoint(renderer, pos.x + x, pos.y + y);
        SDL_RenderDrawPoint(renderer, pos.x - x, pos.y - y);
        SDL_RenderDrawPoint(renderer, pos.x - x, pos.y + y);
        SDL_RenderDrawPoint(renderer, pos.x + y, pos.y - x);
        SDL_RenderDrawPoint(renderer, pos.x + y, pos.y + x);
        SDL_RenderDrawPoint(renderer, pos.x - y, pos.y - x);
        SDL_RenderDrawPoint(renderer, pos.x - y, pos.y + x);

        if (err <= 0)
        {
            y++;
            err += dy;
            dy += 2;
        }
        else if (err > 0)
        {
            x--;
            dx += 2;
            err += dx - radius*2;
        }
    }


    // drawing center and point on endge
    int pointSize = 6;
    SDL_Rect center = {
        static_cast<int>(this->pos.x - pointSize/2),
        static_cast<int>(this->pos.y - pointSize/2),
        pointSize,
        pointSize
    };
    SDL_RenderFillRect(renderer, &center);
 
    SDL_Rect edge = {
        static_cast<int>(this->pos.x + (int)(radius*cos(angle)) - pointSize/2),
        static_cast<int>(this->pos.y + (int)(radius*sin(angle)) - pointSize/2),
        pointSize,
        pointSize
    };
    SDL_RenderFillRect(renderer, &edge);
}

std::tuple<double, double> Circle::project(const Vect2D axis_normal) const
{
    // the interval that is the projection of the circle onto the normal
    double projection_center = this->pos*axis_normal;
    double start = projection_center - radius;
    double end = projection_center + radius;
    return std::tuple<double, double> (start, end);
}

Colision_data Circle::overlap(Polygon* polygon) const
{
    // misspelled intersection => correct
    Colision_data res;
    double intetsection;
    std::tuple<double, double> interval1, interval2;
    for (Segment* s: polygon->get_segments())  
    {
        Vect2D normal = s->normal();
        // verticies in clockwise order
        interval1 = polygon->project(normal);
        interval2 = this->project(normal);

        intetsection = interval_overlap(interval1, interval2);
        // seperating axis found - dont overlap => return zero Vector
        if (intetsection < 0.0) return res;
        else if (res.depth == -1 || (res.depth > intetsection)) 
        {
            res.depth = intetsection;
            res.normal = normal;
        }
    }

    return res;
}

std::vector<Vect2D> Circle::intersection(const Polygon* polygon) const
{
    // find intersection point between circle and convex polygon
    for (Segment* s: polygon->get_segments())
    {
        // check if segment cuts circle
    }
}