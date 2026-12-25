//std
#include <algorithm>

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Force.hpp"
#include "FEA/inc/Mesh/Elements/Element.hpp"

#include "FEA/inc/Draw/Draw.hpp"
#include "FEA/inc/Draw/Mesh.hpp"
#include "FEA/inc/Draw/Boundary.hpp"
#include "FEA/inc/Draw/Geometry.hpp"

#include "FEA/inc/Geometry/Point.hpp"
#include "FEA/inc/Geometry/Geometry.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/Solver.hpp"

namespace fea
{
	namespace draw
	{
		//constructor
		Draw::Draw(const Model* model) : 
			m_mesh{new Mesh{this, model->mesh()}}, 
			m_boundary{new Boundary{this, model->boundary()}}, 
			m_geometry{new Geometry{this, model->geometry()}},
			m_model{model}, m_scale{1.0f}, m_step{0}, m_state_min{0.0f}, m_state_max{0.0f}, m_dof{mesh::nodes::DOF::Translation_1}, m_force{mesh::elements::Force::Axial}, m_palette{canvas::palettes::Palette::Type::Jet}
		{
			//data
			const uint32_t nn = model->mesh()->nodes().size();
			const uint32_t ne = model->mesh()->elements().size();
			const uint32_t ns = model->analysis()->solver()->draw_steps();
			//mode
			m_mode = nn ? Mode::Mesh : Mode::Geometry;
			//allocate
			m_state_data = new float[std::max(nn, ne) * ns];
			m_positions_data = new float[3 * nn * ns];
			m_rotations_data = new float[3 * nn * ns];
			model->analysis()->solver()->draw_positions(m_positions_data, m_scale);
			model->analysis()->solver()->draw_rotations(m_rotations_data, m_scale);
			compute_state();
		}

		//destructor
		Draw::~Draw(void)
		{
			delete m_mesh;
			delete m_boundary;
			delete m_geometry;
			delete[] m_state_data;
			delete[] m_positions_data;
			delete[] m_rotations_data;
		}

		//data
		Mode Draw::mode(Mode mode)
		{
			m_mode = mode;
			compute_state();
			return m_mode;
		}
		Mode Draw::mode(void) const
		{
			return m_mode;
		}

		float Draw::scale(void) const
		{
			return m_scale;
		}
		float Draw::scale(float scale)
		{
			m_model->analysis()->solver()->draw_positions(m_positions_data, scale);
			m_model->analysis()->solver()->draw_rotations(m_rotations_data, scale);
			return m_scale = scale;
		}

		uint32_t Draw::step(void) const
		{
			return m_step;
		}
		uint32_t Draw::step(uint32_t step)
		{
			return m_step = step;
		}

		mesh::nodes::DOF Draw::dof(void) const
		{
			return m_dof;
		}
		mesh::nodes::DOF Draw::dof(mesh::nodes::DOF dof)
		{
			m_dof = dof;
			compute_state();
			return m_dof;
		}

		mesh::elements::Force Draw::force(void) const
		{
			return m_force;
		}
		mesh::elements::Force Draw::force(mesh::elements::Force force)
		{
			m_force = force;
			compute_state();
			return m_force;
		}

		float Draw::state_min(void) const
		{
			return m_state_min;
		}
		float Draw::state_max(void) const
		{
			return m_state_max;
		}

		What& Draw::what(void)
		{
			return m_what;
		}
		const What& Draw::what(void) const
		{
			return m_what;
		}

		Sizes& Draw::sizes(void)
		{
			return m_sizes;
		}
		const Sizes& Draw::sizes(void) const
		{
			return m_sizes;
		}

		Colors& Draw::colors(void)
		{
			return m_colors;
		}
		const Colors& Draw::colors(void) const
		{
			return m_colors;
		}

		canvas::palettes::Palette& Draw::palette(void)
		{
			return m_palette;
		}
		const canvas::palettes::Palette& Draw::palette(void) const
		{
			return m_palette;
		}

		canvas::Color Draw::color_node(uint32_t index) const
		{
			return m_mode == Mode::ResultsNodes ? color_state(state_node(index)) : m_colors.nodes();
		}
		canvas::Color Draw::color_element(uint32_t index, uint32_t index_1, uint32_t index_2, float s) const
		{
			return 
				m_mode == Mode::ResultsNodes ? color_state((1 - s) * state_node(index_1) + s * state_node(index_2)) :
				m_mode == Mode::ResultsElements && state_test(index) ? color_state(state_element(index)) : m_colors.elements();
		}

		const canvas::cameras::BoundingBox& Draw::bounding_box(void) const
		{
			return m_mode == Mode::Geometry ? m_bounding_box_geometry : m_bounding_box_mesh;
		}

		//draw
		void Draw::draw(void)
		{
			if(m_mode != Mode::Geometry)
			{
				m_mesh->draw();
				m_boundary->draw();
			}
			else
			{
				m_geometry->draw();
			}
		}
		void Draw::setup(void)
		{
			if(m_mode != Mode::Geometry)
			{
				m_mesh->setup();
				m_boundary->setup();
			}
			else
			{
				m_geometry->setup();
			}
		}
		void Draw::update(void)
		{
			if(m_mode != Mode::Geometry)
			{
				m_mesh->update();
				m_boundary->update();
			}
			else
			{
				m_geometry->update();
			}
		}

		//compute
		void Draw::compute_state(void)
		{
			m_state_min = m_state_max = 0;
			if(m_mode == Mode::ResultsNodes) compute_state_nodes();
			if(m_mode == Mode::ResultsElements) compute_state_elements();
		}
		void Draw::compute_state_nodes(void)
		{
			//data
			const uint32_t nn = m_model->mesh()->nodes().size();
			const uint32_t ns = m_model->analysis()->solver()->draw_steps();
			//state
			if(nn == 0) return;
			m_model->analysis()->solver()->draw_state(m_state_data, m_dof);
			m_state_min = *std::min_element(m_state_data, m_state_data + nn * ns);
			m_state_max = *std::max_element(m_state_data, m_state_data + nn * ns);
		}
		void Draw::compute_state_elements(void)
		{
			//data
			bool test = false;
			const uint32_t ne = m_model->mesh()->elements().size();
			const uint32_t ns = m_model->analysis()->solver()->draw_steps();
			//state
			m_model->analysis()->solver()->draw_forces(m_state_data, m_force);
			for(uint32_t i = 0; i < ne; i++)
			{
				if(!state_test(i)) continue;
				for(uint32_t j = 0; j < ns; j++)
				{
					const float state = m_state_data[ne * j + i];
					m_state_min = test ? std::min(m_state_min, state) : state;
					m_state_max = test ? std::max(m_state_max, state) : state;
					test = true;
				}
			}
		}
		void Draw::compute_bounding_box_mesh(void)
		{
			//data
			const uint32_t nn = m_model->mesh()->nodes().size();
			const uint32_t ns = m_model->analysis()->solver()->draw_steps();
			//positions
			for(uint32_t i = 0; i < ns; i++)
			{
				for(uint32_t j = 0; j < nn; j++)
				{
					m_bounding_box_mesh.insert_vertex(m_positions_data + 3 * nn * i + 3 * j);
				}
			}
			m_bounding_box_mesh.repair();
		}
		void Draw::compute_bounding_box_geometry(void)
		{
			for(const geometry::Point* point : m_model->geometry()->points())
			{
				m_bounding_box_geometry.insert_vertex(point->position());
			}
			m_bounding_box_geometry.repair();
		}

		//data
		bool Draw::state_test(uint32_t index) const
		{
			return m_model->mesh()->element(index)->force_set() & 1 << uint32_t(m_force);
		}
		float Draw::state_node(uint32_t index) const
		{
			return m_state_data[m_model->mesh()->nodes().size() * m_step + index];
		}
		float Draw::state_element(uint32_t index) const
		{
			return m_state_data[m_model->mesh()->elements().size() * m_step + index];
		}
		canvas::Color Draw::color_state(float state) const
		{
			return m_state_min < m_state_max ? m_palette.color(state, m_state_min, m_state_max) : m_palette.color(0, 0, 1);
		}
		const float* Draw::position(uint32_t index) const
		{
			const uint32_t nn = m_model->mesh()->nodes().size();
			return m_positions_data + 3 * nn * m_step + 3 * index;
		}
		const float* Draw::rotation(uint32_t index) const
		{
			const uint32_t nn = m_model->mesh()->nodes().size();
			return m_rotations_data + 3 * nn * m_step + 3 * index;
		}
	}
}