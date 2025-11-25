#pragma once

#include "../utils/polygon.hpp"
#include "../utils/circle.hpp"
#include "../utils/geometry.hpp"
#include "sprite.hpp"

#include <ranges>
#include <vector>

#define E 0.2

/*
1. find intersections
2. Apply Projective Gauß Seidel
3. For all dyanmic shapes add 
    a) Dynamic collsions
    b) Static collisions
*/


// --- narrow phase collision handler ----

// contact manifold - stores information
struct Manifold
{
    bool coliding = false;
    double depth = -1.0;
    Vect2D normal;
    std::vector<Vect2D> points;
};

// colision data pair 
struct Constraint_pair
{
    Sprite* A;
    Sprite* B;
    Manifold manifold;
};


// contact handler
class Constraint_handler
{
    private:
        std::vector<Constraint_pair> constraint_pairs;  

    public:
        // finding points of intersection
        std::vector<Vect2D> intersection_points(Circle* A, Circle* B);
        std::vector<Vect2D> intersection_points(Polygon* A, Circle* B);
        std::vector<Vect2D> intersection_points(Polygon* A, Polygon* B);

        // checking if overlap
        Colision_data overlap(Circle* A, Circle* B); 
        Colision_data overlap(Polygon* A, Circle* B); 

        Manifold calculate_manifold(Polygon* pA, Polygon* pB);

        // for every dynamic rect build constraint pairs -> called once during beginning of program
        void build_constraint_pairs(std::vector<Sprite*> sprites);

        // apply constraints iteratively with gaus seidel
        void apply_constraint_pair(Constraint_pair& pair);

        // apply positional correction by sperating rects
        void correct_position(Constraint_pair& pair);
        // updating the collsion data
        void update_constraint_pairs();
        void apply_all_constrains();
};

