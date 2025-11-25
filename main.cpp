#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>
#include <iostream>
#include <vector>

#include "utils/geometry.hpp"
#include "utils/polygon.hpp"
#include "utils/circle.hpp"
#include "utils/shape.hpp"
#include "narrowphase/player.hpp"


#include "narrowphase/sprite.hpp"
#include "narrowphase/handler.hpp"

#define SCREEN_WIDTH 1280
#define SCREEN_HEIGHT 720


/*

Projective Gauß Seidel (PGS)

1. Generate Contact Points
2. Apply impuls from previous step to velocities
repeate to convergence:
    3. Solve for new impuls from constraints
    4. Apply impilus to velcoity
5. Apply velocities to position

*/

// ------ App class ------

class App 
{
    private:
        SDL_Renderer* renderer;
        SDL_Window* window;
        SDL_Event event;
        TTF_Font* font;

        // temporary sprite storage
        Player* player;
        std::vector<Polygon* > static_polygons;
        std::vector<DynamicRect* > dynamic_rects;
        std::vector<Polygon*> all_polygons;
        //Circle* circle;


        //std::vector<Sprite* > sprites;
        //Constraint_handler* handler;

       
    public:
        App() : renderer(nullptr), window(nullptr) {};
   
        bool open(int width = 1280, int height = 720)
        {   
            // window setup
            if (SDL_Init(SDL_INIT_VIDEO) < 0) {
                std::cerr << "SDL_Init Error: " << SDL_GetError() << std::endl;
                return false;
            }
            if (SDL_CreateWindowAndRenderer(width, height, SDL_WINDOW_RESIZABLE, &window, &renderer)) {
                std::cerr << "SDL_CreateWindowAndRenderer Error: " << SDL_GetError() << std::endl;
                return false;
            }

            // Initialize SDL_ttf
            if (TTF_Init() == -1) {
                std::cerr << "TTF_Init Error: " << TTF_GetError() << std::endl;
                SDL_Quit();
                return false;
            }

            // font 
            font = TTF_OpenFont("/System/Library/Fonts/SFNSItalic.ttf", 24);
            if (!font) {
                SDL_Log("TTF_OpenFont Error: %s", TTF_GetError());
            }

            return true;
        }

        /*

        void add_static_sprite(Shape* shape)
        {
            Sprite* staticsprite = new Sprite(shape, shape->get_pos());
            sprites.push_back(staticsprite);
        }

        void add_dynamic_sprite(Shape* shape, double mass=30.0)
        {
            double interia = mass*40*40/3; // change this to be shape specific calculation
            Sprite* dynamiccsprite = new Sprite(shape, shape->get_pos(), 1.0/mass);
            sprites.push_back(dynamiccsprite);
        }
        */

        void initialise()
        {
            // dynamic polygons
            player = new Player(Vect2D(300, 100), 40, 30);

            // !!!!!!!!!!!!!!!!!!! change this to sprite rather than dynamic rect !!!!!!!!!!!!!!!!!!!

            DynamicRect* block1 = new DynamicRect(Vect2D(850, 120), 30, 30);
            DynamicRect* block2 = new DynamicRect(Vect2D(850, 60), 25, 30);
            DynamicRect* block3 = new DynamicRect(Vect2D(850, 0), 25, 30);
            DynamicRect* block4 = new DynamicRect(Vect2D(1000, 0), 25, 30);

            //this->add_dynamic_sprite(block1);
            //this->add_dynamic_sprite(block2);
            //this->add_dynamic_sprite(block3);
            //this->add_dynamic_sprite(block4);


            dynamic_rects.push_back(player);
            dynamic_rects.push_back(block1);
            dynamic_rects.push_back(block2);
            dynamic_rects.push_back(block3);
            dynamic_rects.push_back(block4);

            

            // static polygons
            Rect* platform = new Rect(Vect2D(700, 500), 400, 10);
            Rect* platform2 = new Rect(Vect2D(860, 330), 130, 10);
            //Rect* wall = new Rect(Vect2D(500, 450), 20, 40);
            Triangle* triangle = new Triangle(Vect2D(1060, 320), 200, 150, true);
            Triangle* triangle2 = new Triangle(Vect2D(400, 490), 100, 100, false);
            Triangle* triangle3 = new Triangle(Vect2D(1050, 490), 100, 100, true);
            std::vector<Vect2D > verticies = {Vect2D(300, 440), Vect2D(320, 460), Vect2D(350, 470), Vect2D(400, 280), Vect2D(200, 200)};
            Polygon* shape = new Polygon(verticies);
            
            /*
            this->add_static_sprite(platform);
            this->add_static_sprite(platform2);
            this->add_static_sprite(triangle);
            this->add_static_sprite(triangle2);
            this->add_static_sprite(triangle3);
            this->add_static_sprite(shape);
            */


            /*
            handler = new Constraint_handler();
            handler->build_constraint_pairs(sprites);
            */

            static_polygons.push_back(platform);
            static_polygons.push_back(platform2);
            //static_polygons.push_back(wall);
            static_polygons.push_back(triangle);
            static_polygons.push_back(triangle2);
            static_polygons.push_back(triangle3);
            static_polygons.push_back(shape);

            //circle = new Circle(Vect2D(300, 200), 30);

            all_polygons.reserve(static_polygons.size() + dynamic_rects.size());
            all_polygons.insert(all_polygons.end(), static_polygons.begin(), static_polygons.end());
            for (DynamicRect* d : dynamic_rects) all_polygons.push_back(static_cast<Polygon*>(d));
        }

        void render_text(const std::string& message, int x, int y)
        {
            if (!font) return;

            SDL_Surface* surface = TTF_RenderText_Solid(font, message.c_str(), {255,255,255,255});
            if (!surface) {
                SDL_Log("TTF_RenderText_Solid Error: %s", TTF_GetError());
                return;
            }

            SDL_Texture* texture = SDL_CreateTextureFromSurface(renderer, surface);
            SDL_FreeSurface(surface);
            if (!texture) {
                SDL_Log("SDL_CreateTextureFromSurface Error: %s", SDL_GetError());
                return;
            }

            SDL_Rect dstrect = { x, y, 0, 0 };
            SDL_QueryTexture(texture, NULL, NULL, &dstrect.w, &dstrect.h);

            SDL_RenderCopy(renderer, texture, NULL, &dstrect);
            SDL_DestroyTexture(texture);
        }

        void render_stats()
        {
            Vect2D vel = player->get_vel();

            // scalling quantities so more readable
            render_text("XVel: " + std::to_string((int)(vel.x*10)), SCREEN_WIDTH-150, 10);
            render_text("YVel: " + std::to_string((int)(-vel.y*10)), SCREEN_WIDTH-150, 40);
            render_text("AVel: " + std::to_string((int)(player->get_angvel()*100)), SCREEN_WIDTH-150, 70);
        }

        void run() 
        {
            bool running = true;
            while (running)
            {
                // input for closing
                while (SDL_PollEvent(&event))
                {
                    if (event.type == SDL_QUIT) running = false;
                }

                // render                 
                SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255); // black background
                SDL_RenderClear(renderer);
                SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255); // white color

                // update sprites
                player->input();
                
                //player->update();
                // update 

                /*
                player->update();
                //for (Sprite* sprite: this->sprites) sprite->update();
                handler->apply_all_constrains();    
                for (Sprite* sprite: this->sprites) sprite->get_shape()->render(renderer);
                */
                


                for (DynamicRect* rect: this->dynamic_rects) rect->update();
                
                // appling constraints iterativly
                for (int i=0; i<15; i++)
                {

                    for (DynamicRect* rect: this->dynamic_rects)
                    {
                        rect->static_constraints(this->static_polygons);
                        rect->dynamic_constrains(this->dynamic_rects);
                    }
                }


                for (DynamicRect* rect: this->dynamic_rects)
                {
                    rect->pos_correct(this->all_polygons);
                }

                for (DynamicRect* rect: this->dynamic_rects) rect->clamp();

                for (Polygon* p: this->all_polygons) p->render(renderer);



                //circle->render(renderer);

                // rending stats
                this->render_stats();

                SDL_RenderPresent(renderer);
                SDL_Delay(16);
            }
        }

        void close() {
            if (font) TTF_CloseFont(font);
            if (renderer) SDL_DestroyRenderer(renderer);
            if (window) SDL_DestroyWindow(window);
            TTF_Quit();
            SDL_Quit();
        }

        ~App() {
            delete player;
            close();
        }
};

int main(int argc, char** argv)
{
    App app;
    if (!app.open()) return 1;
    app.initialise();
    app.run();
    return 0;
}