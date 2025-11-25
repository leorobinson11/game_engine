#include "handler.hpp"

/*
1. find intersections
2. Apply Projective Gauß Seidel
3. For all dyanmic shapes add 
    a) Dynamic collsions
    b) Static collisions
*/


// --- narrow phase collision handler ----

// for every dynamic rect build constraint pairs -> called once during beginning of program
void Constraint_handler::build_constraint_pairs(std::vector<Sprite*> sprites)
{
    // dynamic pairs
    for (int i=0; i<sprites.size(); i++)
    {
        Sprite* A = sprites[i];
        
        for (int j=i+1; j<sprites.size(); j++)
        {
            Sprite* B = sprites[j];
            if (A->invmass == 0.0 && B->invmass == 0.0) continue;
            Constraint_pair pair;
            pair.A = A;
            pair.B = B;
            this->constraint_pairs.push_back(pair);
        }
    }
};

// finding points of intersection
std::vector<Vect2D> Constraint_handler::intersection_points(Polygon* A, Polygon* B)
{
    // ineficient change to line sweep algorithm 
    std::vector<Vect2D > intersections;
    for (const Segment* s: A->get_segments())
    {
        for (const Segment* f: B->get_segments())
        {
            if (s->intersects(f)) 
            {
                intersections.push_back(s->intersection(f));
            }       
        }
    }
    return intersections;
};

// checking if overlap
Manifold Constraint_handler::calculate_manifold(Polygon* pA, Polygon* pB)
{
    // using seperating axis theorem for convex polygons to return minimum vector required to sperated
    // the unit normals of both edges are used to test for intersection
    Manifold manifold;
    double intersection;
    std::tuple<double, double> interval1, interval2;
    
    for (const Segment* s: pA->get_segments())  
    {
        Vect2D normal = s->normal();
        // verticies in clockwise order
        interval1 = pA->project(normal);
        interval2 = pB->project(normal);
        intersection = interval_overlap(interval1, interval2);
        // seperating axis found - dont overlap => return zero Vector
        if (intersection < 0.0) return manifold;
        else if (manifold.depth == -1 || (manifold.depth > intersection)) 
        {
            manifold.depth = intersection;
            manifold.normal = normal;
        }
    }
    for (const Segment* s: pB->get_segments())  
    {
        Vect2D normal = s->normal();
        // verticies in clockwise order
        interval1 = pA->project(normal);
        interval2 = pB->project(normal);
        intersection = interval_overlap(interval1, interval2);
        // seperating axis found - dont overlap => return zero vector
        if (intersection < 0.0) return manifold;
        else if (manifold.depth == -1 || manifold.depth > intersection) 
        {
            manifold.depth = intersection;
            manifold.normal = normal;
        }
    }

    Vect2D r = pB->get_pos() - pA->get_pos();
    if (r * manifold.normal > 0.0) manifold.normal = -1 * manifold.normal;
    // returning the manifold data
    manifold.coliding = true;

    std::cout << "x" << std::endl;


    // calculate the points of intersection
    manifold.points = this->intersection_points(pA, pB);
    return manifold;
}; 


// apply constraints iteratively with gaus seidel
void Constraint_handler::apply_constraint_pair(Constraint_pair& pair)
{
    Manifold manifold = pair.manifold;
    if (!manifold.coliding) return;
    Sprite* A = pair.A;
    Sprite* B = pair.B;

    // velocity of the colision points
    Vect2D cp;
    for (const Vect2D& p: manifold.points) cp += p;
    cp = (1.0 / manifold.points.size()) * cp; // chosing center as colisionpoint

    Vect2D r1 = cp - A->pos;            
    Vect2D pvel1 = A->vel + A->angvel * r1.orthogonal();

    Vect2D r2 = cp - B->pos;
    Vect2D pvel2 = B->vel + B->angvel * r2.orthogonal();

    // relative velocity
    Vect2D vrel = pvel2 - pvel1;

    // calculating impuls
    double cross1 = (r1 ^ manifold.normal) * (r1 ^ manifold.normal) * A->invinertia;
    double cross2 = (r2 ^ manifold.normal) * (r2 ^ manifold.normal) * B->invinertia;
    double scale = A->invmass + B->invmass + cross1 + cross2;
    double j = (1+E)*(vrel*manifold.normal)/scale;

    A->vel = A->vel + (j*A->invmass*manifold.normal);
    A->angvel = A->angvel + (r1^manifold.normal)*j*A->invinertia;

    B->vel = B->vel - (j*B->invmass*manifold.normal);
    B->angvel = B->angvel - (r2^manifold.normal)*j*B->invinertia;
};

// apply positional correction by sperating rects
void Constraint_handler::correct_position(Constraint_pair& pair)
{
    Sprite* A = pair.A;
    Sprite* B = pair.B;
    Manifold manifold = pair.manifold;

    // velocity of the colision points
    Vect2D cp = Vect2D();
    for (const Vect2D& p: manifold.points) cp += p;
    cp = (1.0 / manifold.points.size()) * cp; // chosing center as colisionpoint

    if (manifold.depth > 0.0)
    {   
        // seperating from all coliding polygons
        if (A->invmass != 0.0) A->translate(manifold.depth * manifold.normal);

        if (B->invmass != 0.0) B->translate(-manifold.depth * manifold.normal);
    }
    // checking if grounded
    if (manifold.normal.y < -0.7)  A->grounded = true;   
    else if (manifold.normal.y > 0.7) B->grounded = true;
}

// updating the collsion data
void Constraint_handler::update_constraint_pairs()
{
    for (Constraint_pair& pair: this->constraint_pairs)
    {
        /*
        if (auto pA = dynamic_cast<Polygon*>(pair.A->shape); pA)
        if (auto pB = dynamic_cast<Polygon*>(pair.B->shape); pB)
        {
            pair.manifold = this->calculate_manifold(pA, pB);
            continue;
        }
        */


        pair.manifold = this->calculate_manifold(dynamic_cast<Polygon*>(pair.A->shape), dynamic_cast<Polygon*>(pair.B->shape));
    }
};

void Constraint_handler::apply_all_constrains()
{
    // continue checking here
    this->update_constraint_pairs();
    for (int i=0; i<15; i++)
    {
        for (Constraint_pair& pair: this->constraint_pairs) 
        {
            this->apply_constraint_pair(pair);
        }
    }

    for (Constraint_pair& pair: this->constraint_pairs) 
    {
        this->correct_position(pair);
    }
}
