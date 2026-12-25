//std
#include <thread>
#include <stdexcept>

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Nodes/Node.hpp"
#include "FEA/inc/Mesh/Elements/Force.hpp"
#include "FEA/inc/Mesh/Elements/Element.hpp"

#include "FEA/inc/Draw/Draw.hpp"
#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/Solver.hpp"

//Canvas
#include "Canvas/inc/API/Loader.hpp"
#include "Canvas/inc/Lights/Ambient.hpp"
#include "Canvas/inc/Lights/Direction.hpp"

static const char command[] = "ffmpeg -y -f rawvideo -loglevel error -pixel_format rgba -video_size %dx%d -framerate 60 -i - -vf vflip -c:v libx264 -preset medium -crf 18 -pix_fmt yuv444p video.mp4";

namespace fea
{
	namespace draw
	{
		//destructor
		Engine::Engine(const Model *model) : m_draw{nullptr}, m_playing{false}, m_show_fps{false}, m_framerate{60}, m_model{model}
		{
			setup_glfw();
			setup_scene();
			setup_callbacks();
		}

		//destructort
		Engine::~Engine(void)
		{
			delete m_scene;
			glfwTerminate();
		}

		//start
		void Engine::start(void)
		{
			//setup
			setup_palette();
			m_scene->setup();
			m_scene->update();
			//loop
			glfwSetTime(0);
			float t1 = 0, t2;
			while (!glfwWindowShouldClose(m_window))
			{
				//time
				t2 = (float) glfwGetTime();
				//play
				if(m_playing)
				{
					update_step_increase(m_window);
					const uint32_t t = uint32_t(1000 / m_framerate);
					std::this_thread::sleep_for(std::chrono::milliseconds(t));
				}
				//animations
				glfwPollEvents();
				m_scene->time(t2);
				m_scene->update_animations();
				//draw
				m_scene->draw();
				glfwSwapBuffers(m_window);
				//framerate
				print_fps(t1, t2);
			}
		}

		//data
		Draw* Engine::draw(void)
		{
			return m_draw;
		}

		bool Engine::show_fps(void) const
		{
			return m_show_fps;
		}
		bool Engine::show_fps(bool show_fps)
		{
			return m_show_fps = show_fps;
		}

		double Engine::framerate(void) const
		{
			return m_framerate;
		}
		double Engine::framerate(double framerate)
		{
			return m_framerate = framerate;
		}

		//plot
		void Engine::plot(const char* path)
		{
			std::string path_modified;
			for(const char* p = path; *p; p++)
			{
				if(*p == ' ') path_modified += '\\';
				path_modified += *p;
			}
			std::string command = "gnuplot -p " + path_modified;
			if(system(command.c_str()))
			{
				throw std::runtime_error("Error: Gnuplot call failed!");
			}
		}

		//setup
		void Engine::setup_glfw(void)
		{
			//library
			if(glfwInit() != GLFW_TRUE)
			{
				throw std::runtime_error("GLFW initialization failed!");
			}
			//window
			glfwWindowHint(GLFW_SAMPLES, 4);
			glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
			glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 6);
			glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
			m_window = glfwCreateWindow(900, 900, "Canvas", nullptr, nullptr);
			if(!m_window)
			{
				glfwTerminate();
				throw std::runtime_error("GLFW window initialization failed!");
			}
			//context
			glfwMakeContextCurrent(m_window);
			//v-sync
			glfwSwapInterval(0);
			//functions
			canvas::load_functions();
		}
		void Engine::setup_scene(void)
		{
			//scene
			m_scene = new canvas::Scene;
			canvas::shaders::Shader::add_path("../Canvas/shd/");
			//draw
			m_draw = new Draw{m_model};
			m_draw->compute_bounding_box_mesh();
			m_draw->compute_bounding_box_geometry();
			//objects
			m_scene->add_font("times");
			m_scene->add_object(m_draw);
			m_scene->add_object(m_palette = new canvas::objects::Palette);
			//lights
			m_scene->light().add_direction();
			m_scene->light().add_direction();
			m_scene->light().ambient()->color({0.30f, 0.30f, 0.30f});
			m_scene->light().direction(0)->color({0.60f, 0.60f, 0.60f});
			m_scene->light().direction(1)->color({0.30f, 0.30f, 0.30f});
			m_scene->light().direction(0)->direction({+1.00f, +2.00f, +3.00f});
			m_scene->light().direction(1)->direction({-1.00f, -2.00f, -3.00f});
			//camera
			setup_palette();
			m_scene->setup();
			m_scene->update();
			m_scene->camera().fixed_bounding_box(true);
			m_scene->camera().bounding_box(m_draw->bounding_box());
			//screen
			int32_t width, height;
			glfwGetWindowSize(m_window, &width, &height);
			m_scene->camera().callback_reshape(width, height);
		}
		void Engine::setup_palette(void)
		{
			m_palette->min(m_draw->state_min());
			m_palette->max(m_draw->state_max());
			m_palette->palette().type(m_draw->palette().type());
			m_palette->visible(m_draw->mode() == Mode::ResultsNodes || m_draw->mode() == Mode::ResultsElements);
		}
		void Engine::setup_callbacks(void)
		{
			glfwSetWindowUserPointer(m_window, this);
			glfwSetKeyCallback(m_window, callback_keyboard);
			glfwSetScrollCallback(m_window, callback_wheel);
			glfwSetWindowSizeCallback(m_window, callback_resize);
			glfwSetCursorPosCallback(m_window, callback_position);
			glfwSetMouseButtonCallback(m_window, callback_button);
		}

		//print
		void Engine::print_fps(float &t1, float t2)
		{
			t1 = t2;
			if(m_show_fps) printf("FPS: %d\n", uint32_t(1 / (t2 - t1)));
		}

		//update
		void Engine::update_state(GLFWwindow* window)
		{
			//data
			uint32_t dof_set = 0;
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			const char* names[] = {
				"Translation 1", "Translation 2", "Translation 3", 
				"Rotation 1", "Rotation 2", "Rotation 3", "Temperature"
			};
			//check
			if(engine->m_draw->mode() == Mode::Geometry) return;
			//dof
			for(const mesh::nodes::Node* node : engine->m_model->mesh()->nodes())
			{
				dof_set |= node->dof_set();
			}
			uint32_t dof = engine->m_draw->mode() == Mode::ResultsNodes ? uint32_t(engine->m_draw->dof()) + 1 : 0;
			while(dof < uint32_t(mesh::nodes::DOF::Last) && ~dof_set & 1 << dof) dof++;
			//state
			if(dof == uint32_t(mesh::nodes::DOF::Last))
			{
				engine->m_draw->mode(Mode::Mesh);
				printf("State: none\n");
			}
			else
			{
				engine->m_draw->dof(mesh::nodes::DOF(dof));
				engine->m_draw->mode(Mode::ResultsNodes);
				printf("State: %s min: %+.2e max: %+.2e\n", names[dof], engine->m_draw->state_min(), engine->m_draw->state_max());
			}
			//update
			engine->setup_palette();
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_forces(GLFWwindow* window)
		{
			//data
			uint32_t force_set = 0;
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			const char* names[] = {
				"Axial", "Shear 2", "Shear 3", "Torsion", "Bending 2", "Bending 3"
			};
			//check
			if(engine->m_draw->mode() == Mode::Geometry) return;
			//force
			for(const mesh::elements::Element* element : engine->m_model->mesh()->elements())
			{
				force_set |= element->force_set();
			}
			uint32_t force = engine->m_draw->mode() == Mode::ResultsElements ? uint32_t(engine->m_draw->force()) + 1 : 0;
			while(force < uint32_t(mesh::elements::Force::Last) && ~force_set & 1 << force) force++;
			//state
			if(force == uint32_t(mesh::elements::Force::Last))
			{
				engine->m_draw->mode(Mode::Mesh);
				printf("State: none\n");
			}
			else
			{
				engine->m_draw->force(mesh::elements::Force(force));
				engine->m_draw->mode(Mode::ResultsElements);
				printf("State: %s min: %+.2e max: %+.2e\n", names[force], engine->m_draw->state_min(), engine->m_draw->state_max());
			}
			//update
			engine->setup_palette();
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_nodes(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//nodes
			engine->m_draw->what().nodes(!engine->m_draw->what().nodes());
			//update
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_loads(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//loads
			engine->m_draw->what().loads(!engine->m_draw->what().loads());
			//update
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_volume(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//volume
			engine->m_draw->what().volume(!engine->m_draw->what().volume());
			//update
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_playing(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//playing
			engine->m_playing = !engine->m_playing;
		}
		void Engine::update_elements(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//elements
			engine->m_draw->what().elements(!engine->m_draw->what().elements());
			//update
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_supports(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//supports
			engine->m_draw->what().supports(!engine->m_draw->what().supports());
			//update
			engine->m_scene->setup();
			engine->m_scene->update();
		}
		void Engine::update_recording(GLFWwindow* window)
		{
			//data
			char buffer[512];
			int32_t width, height;
			glReadBuffer(GL_BACK);
			glPixelStorei(GL_PACK_ALIGNMENT, 1);
			glfwGetFramebufferSize(window, &width, &height);
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			const uint32_t ns = engine->m_model->analysis()->solver()->draw_steps();
			//command
			sprintf(buffer, command, width, height);
			//stream
			FILE* stream = popen(buffer, "w");
			uint8_t* pixels = new uint8_t[4 * width * height];
			//steps
			engine->m_playing = false;
			for(uint32_t i = 0; i < ns; i++)
			{
				engine->m_draw->step(i);
				engine->m_scene->update();
				engine->m_scene->draw();
				glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
				fwrite(pixels, sizeof(uint8_t), 4 * width * height, stream);
				glfwSwapBuffers(window);
			}
			//close
			pclose(stream);
			delete[] pixels;
		}
		void Engine::update_step_last(GLFWwindow* window)
		{
			//data
			const Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			const uint32_t ns = engine->m_model->analysis()->solver()->draw_steps();
			//draw
			engine->m_draw->step(ns - 1);
			if(!engine->m_show_fps) printf("step: %d\n", ns - 1);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_first(GLFWwindow* window)
		{
			//data
			const Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//draw
			engine->m_draw->step(0);
			if(!engine->m_show_fps) printf("step: %d\n", 0);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_increase(GLFWwindow* window)
		{
			//data
			const Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//step
			const uint32_t is = engine->m_draw->m_step;
			const uint32_t ns = engine->m_model->analysis()->solver()->draw_steps();
			//draw
			engine->m_draw->step((is + 1) % ns);
			if(!engine->m_show_fps) printf("step: %d\n", (is + 1) % ns);
			//update
			engine->m_scene->update();
		}
		void Engine::update_step_decrease(GLFWwindow* window)
		{
			//data
			const Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//step
			const uint32_t is = engine->m_draw->m_step;
			const uint32_t ns = engine->m_model->analysis()->solver()->draw_steps();
			//draw
			engine->m_draw->step(is != 0 ? is - 1 : ns - 1);
			if(!engine->m_show_fps) printf("step: %d\n", is != 0 ? is - 1 : ns - 1);
			//update
			engine->m_scene->update();
		}
		void Engine::update_framerate_increase(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//framerate
			engine->m_framerate *= 1.10;
		}
		void Engine::update_framerate_decrease(GLFWwindow* window)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//framerate
			engine->m_framerate /= 1.10;
		}

		//canvas
		uint32_t Engine::canvas_modifiers(int32_t glfw_modifiers)
		{
			//data
			int32_t glfw_list[] = {
				GLFW_MOD_ALT, GLFW_MOD_SHIFT, GLFW_MOD_CONTROL};
			canvas::modifier canvas_list[] = {
				canvas::modifier::alt, canvas::modifier::shift, canvas::modifier::control};
			//modifiers
			uint32_t canvas_modifiers = 0;
			for(uint32_t i = 0; i < 3; i++)
			{
				if(glfw_modifiers & glfw_list[i])
				{
					canvas_modifiers |= uint32_t(canvas_list[i]);
				}
			}
			//return
			return canvas_modifiers;
		}
		canvas::button Engine::canvas_button(int32_t glfw_button)
		{
			//data
			int32_t glfw_list[] = {
				GLFW_MOUSE_BUTTON_LEFT, GLFW_MOUSE_BUTTON_RIGHT, GLFW_MOUSE_BUTTON_MIDDLE};
			canvas::button canvas_list[] = {
				canvas::button::left, canvas::button::right, canvas::button::middle};
			//modifiers
			for(uint32_t i = 0; i < 3; i++)
			{
				if(glfw_button == glfw_list[i])
				{
					return canvas_list[i];
				}
			}
			//return
			return canvas::button::none;
		}

		//callbacks
		void Engine::callback_wheel(GLFWwindow* window, double dx1, double dx2)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//camera
			engine->m_scene->camera().callback_wheel(dx2 < 0);
			//update
			glfwSwapBuffers(window);
		}
		void Engine::callback_button(GLFWwindow* window, int32_t button, int32_t action, int32_t modifiers)
		{
			//data
			double x1, x2;
			glfwGetCursorPos(window, &x1, &x2);
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//callback
			engine->m_scene->camera().callback_mouse(canvas_button(button), action == GLFW_PRESS, int32_t(x1), int32_t(x2), canvas_modifiers(modifiers));
			//update
			glfwSwapBuffers(window);
		}
		void Engine::callback_resize(GLFWwindow* window, int32_t width, int32_t height)
		{
			//data
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//camera
			engine->m_scene->camera().callback_reshape(width, height);
			//update
			engine->m_scene->update();
		}
		void Engine::callback_position(GLFWwindow* window, double x1, double x2)
		{
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			engine->m_scene->camera().callback_motion(int32_t(x1), int32_t(x2));
			glfwSwapBuffers(window);
		}
		void Engine::callback_keyboard(GLFWwindow* window, int32_t key, int32_t scancode, int32_t action, int32_t mods)
		{
			//data
			if(action == GLFW_RELEASE) return;
			const bool shift = mods & GLFW_MOD_SHIFT;
			const bool control = mods & GLFW_MOD_CONTROL;
			const char *key_name = glfwGetKeyName(key, 0);
			Engine *engine = (Engine*) glfwGetWindowUserPointer(window);
			//play
			if(shift && key == GLFW_KEY_P) update_playing(window);
			//results
			else if(control && shift && key == GLFW_KEY_N) update_state(window);
			else if(control && shift && key == GLFW_KEY_E) update_forces(window);
			//what
			else if(shift && key == GLFW_KEY_N) update_nodes(window);
			else if(shift && key == GLFW_KEY_L) update_loads(window);
			else if(shift && key == GLFW_KEY_E) update_elements(window);
			else if(shift && key == GLFW_KEY_S) update_supports(window);
			else if(shift && key == GLFW_KEY_V) update_volume(window);
			//recording
			else if(shift && key == GLFW_KEY_R) update_recording(window);
			//step
			else if(control && shift && key == GLFW_KEY_LEFT) update_step_first(window);
			else if(control && shift && key == GLFW_KEY_RIGHT) update_step_last(window);
			else if(!control && shift && key == GLFW_KEY_LEFT) update_step_decrease(window);
			else if(!control && shift && key == GLFW_KEY_RIGHT) update_step_increase(window);
			//framerate
			else if(!control && shift && key == GLFW_KEY_UP) update_framerate_increase(window);
			else if(!control && shift && key == GLFW_KEY_DOWN) update_framerate_decrease(window);
			//camera
			else if(key_name) engine->m_scene->camera().callback_key(*key_name);
			//close
			else if(key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(window, true);
		}
	}
}