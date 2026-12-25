#pragma once

//glfw
#include <GLFW/glfw3.h>

//Canvas
#include "Canvas/inc/Scene/Scene.hpp"
#include "Canvas/inc/Objects/Image/Palette.hpp"

namespace fea
{
	class Model;
	namespace draw
	{
		class Draw;
	}
}

namespace fea
{
	namespace draw
	{
		class Engine
		{
		public:
			//constructor
			Engine(const Model*);

			//destructor
			~Engine(void);

			//start
			void start(void);

			//data
			Draw* draw(void);

			bool show_fps(bool);
			bool show_fps(void) const;

			double framerate(double);
			double framerate(void) const;

			//plot
			static void plot(const char*);

		private:
			//setup
			void setup_glfw(void);
			void setup_scene(void);
			void setup_palette(void);
			void setup_callbacks(void);

			//print
			void print_fps(float&, float);

			//update
			static void update_state(GLFWwindow*);
			static void update_forces(GLFWwindow*);
			static void update_nodes(GLFWwindow*);
			static void update_loads(GLFWwindow*);
			static void update_volume(GLFWwindow*);
			static void update_playing(GLFWwindow*);
			static void update_elements(GLFWwindow*);
			static void update_supports(GLFWwindow*);
			static void update_recording(GLFWwindow*);
			static void update_step_last(GLFWwindow*);
			static void update_step_first(GLFWwindow*);
			static void update_step_increase(GLFWwindow*);
			static void update_step_decrease(GLFWwindow*);
			static void update_framerate_increase(GLFWwindow*);
			static void update_framerate_decrease(GLFWwindow*);

			//canvas
			static uint32_t canvas_modifiers(int32_t);
			static canvas::button canvas_button(int32_t);

			//callbacks
			static void callback_wheel(GLFWwindow*, double, double);
			static void callback_button(GLFWwindow*, int, int, int);
			static void callback_resize(GLFWwindow*, int32_t, int32_t);
			static void callback_position(GLFWwindow*, double, double);
			static void callback_keyboard(GLFWwindow*, int32_t, int32_t, int32_t, int32_t);

			//data
			Draw* m_draw;
			bool m_playing;
			bool m_show_fps;
			double m_framerate;
			const Model* m_model;
			GLFWwindow* m_window;
			canvas::Scene* m_scene;
			canvas::objects::Palette* m_palette;
		};
	}
}