#pragma once

//Math
#include "Math/inc/Linear/Matrix.hpp"

//Canvas
#include "Canvas/inc/Colors/Color.hpp"

//sections
#include "Sections/inc/Section.hpp"

//FEA
#include "FEA/inc/Mesh/Elements/Mechanic/Mechanic.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Frame : public Mechanic
			{
			protected:
				//constructor
				Frame(void);

				//destructor
				~Frame(void);

			public:
				//data
				static uint32_t draw_mesh(void);
				static uint32_t draw_mesh(uint32_t);

				const sections::Section* section(void) const;
				const sections::Section* section(sections::Section*);

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;

				//draw
				void draw_setup(draw::Data&) const override;
				void draw_update(draw::Data&) const override;
				virtual uint32_t draw_segments(const draw::Data&) const;
				void draw_update_lines(draw::Data&, const math::Vec3*, const canvas::Color*) const;
				void draw_update_volume(draw::Data&, const math::Vec3*, const math::Mat3*, const canvas::Color*) const;

				virtual void draw_frames(const draw::Data&, math::Vec3*, math::Mat3*) const = 0;

				//data
				double m_Lr;
				static uint32_t m_draw_mesh;
				const sections::Section* m_section;
			};
		}
	}
}