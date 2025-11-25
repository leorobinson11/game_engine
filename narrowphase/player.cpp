#include "player.hpp"


Player::Player(Vect2D pos, int halfwidth, double mass) : DynamicRect(pos, halfwidth, mass) {}

Vect2D Player::get_vel() const
{
    return this->vel;
}

double Player::get_angvel() const
{
    return this->angvel;
}

void Player::input() 
{
    // shift to player 
    const Uint8* state = SDL_GetKeyboardState(nullptr);

    // vertical
    if (state[SDL_SCANCODE_D]) 
    {
        if (this->vel.x < 12) this->vel.x += 1;
    }
    else if (this->vel.x > 0) this->vel.x -= 1;

    if (state[SDL_SCANCODE_A]) 
    {
        if (this->vel.x > -12) this->vel.x -= 1;
    }
    else if (this->vel.x < 0) this->vel.x += 1;


    // horizontal
    if (state[SDL_SCANCODE_W] && this->grounded) 
    {
        this->grounded = false;
        this->vel.y = -15.0;
    } 
}
