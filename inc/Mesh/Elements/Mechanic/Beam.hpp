#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"
#include "Math/inc/Quadrature/Quadrature.hpp"

//FEA
#include "FEA/inc/Mesh/Points/Section.hpp"
#include "FEA/inc/Mesh/Shapes/1D/Line.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Frame.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Beam : public Frame
			{
			public:
				//constructor
				Beam(void);

				//destructor
				~Beam(void);

				//data
				static bool shear(bool);
				static bool shear(void);

				static uint32_t draw_mesh(void);
				static uint32_t draw_mesh(uint32_t);

				math::quadrature::Quadrature& quadrature(void);

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;
				void update(void) override;
				void restore(void) override;

				//draw
				void draw_setup(draw::Data&) const override;
				void draw_update(draw::Data&) const override;
				void draw_update_lines(draw::Data&, const math::Vec3*) const;
				void draw_update_volume(draw::Data&, const sections::Boundary&, const math::Vec3*, const math::Mat3*) const;
				virtual void draw_frames(const draw::Data&, math::Vec3*, math::Mat3*) const = 0;

				//data
				static bool m_shear;
				static uint32_t m_draw_mesh;

				shapes::Line* m_shape;
				std::vector<points::Section> m_points;
				math::quadrature::Quadrature m_quadrature;
			};
		}
	}
}