#pragma once

//std
#include <cstdint>

//FEA
#include "FEA/inc/Draw/Mode.hpp"
#include "FEA/inc/Draw/What.hpp"
#include "FEA/inc/Draw/Sizes.hpp"
#include "FEA/inc/Draw/Colors.hpp"

//Canvas
#include "Canvas/inc/Objects/Object.hpp"
#include "Canvas/inc/Palettes/Palette.hpp"
#include "Canvas/inc/Cameras/BoundingBox.hpp"

namespace fea
{
	class Model;
	namespace mesh
	{
		namespace nodes
		{
			enum class DOF : uint32_t;
		}
		namespace elements
		{
			enum class Force : uint32_t;
		}
	}
	namespace draw
	{
		class Mesh;
		class Engine;
		class Boundary;
		class Geometry;
	}
}

namespace fea
{
	namespace draw
	{
		class Draw : public canvas::objects::Object
		{
		public:
			//constructor
			Draw(const Model*);

			//destructor
			~Draw(void);

			//data
			Mode mode(Mode);
			Mode mode(void) const;

			float scale(float);
			float scale(void) const;

			uint32_t step(uint32_t);
			uint32_t step(void) const;

			float state_min(void) const;
			float state_max(void) const;

			mesh::nodes::DOF dof(void) const;
			mesh::nodes::DOF dof(mesh::nodes::DOF);

			mesh::elements::Force force(void) const;
			mesh::elements::Force force(mesh::elements::Force);

			What& what(void);
			const What& what(void) const;

			Sizes& sizes(void);
			const Sizes& sizes(void) const;

			Colors& colors(void);
			const Colors& colors(void) const;

			canvas::palettes::Palette& palette(void);
			const canvas::palettes::Palette& palette(void) const;

			canvas::Color color_node(uint32_t) const;
			canvas::Color color_element(uint32_t, uint32_t, uint32_t, float) const;

			const canvas::cameras::BoundingBox& bounding_box(void) const;

		protected:
			//draw
			void draw(void) override;
			void setup(void) override;
			void update(void) override;

			//compute
			void compute_state(void);
			void compute_state_nodes(void);
			void compute_state_elements(void);
			void compute_bounding_box_mesh(void);
			void compute_bounding_box_geometry(void);

			//data
			bool state_test(uint32_t) const;
			float state_node(uint32_t) const;
			float state_element(uint32_t) const;
			canvas::Color color_state(float) const;
			const float* position(uint32_t) const;
			const float* rotation(uint32_t) const;

			//data
			Mode m_mode;
			What m_what;
			Sizes m_sizes;
			Colors m_colors;
			
			Mesh* m_mesh;
			Boundary* m_boundary;
			Geometry* m_geometry;
			const Model* m_model;
			
			float m_scale;
			uint32_t m_step;
			float* m_positions_data;
			float* m_rotations_data;
			
			float m_state_min;
			float m_state_max;
			float* m_state_data;
			mesh::nodes::DOF m_dof;
			mesh::elements::Force m_force;
			
			canvas::palettes::Palette m_palette;
			canvas::cameras::BoundingBox m_bounding_box_mesh;
			canvas::cameras::BoundingBox m_bounding_box_geometry;

			//friends
			friend class fea::draw::Mesh;
			friend class fea::draw::Engine;
			friend class fea::draw::Boundary;
			friend class fea::draw::Geometry;
		};
	}
}