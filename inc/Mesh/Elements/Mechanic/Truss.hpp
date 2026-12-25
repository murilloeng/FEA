#pragma once

//Materials
#include "Materials/inc/Mechanic/Point.hpp"

//FEA
#include "FEA/inc/Mesh/Elements/Mechanic/Frame.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/StrainMeasure.hpp"

namespace fea
{
	namespace mesh
	{
		namespace elements
		{
			class Truss : public Frame
			{
			protected:
				//constructor
				Truss(void);

				//destructor
				~Truss(void);

				//save
				void save(FILE*) const override;

			public:
				//data
				double residual_stress(double);
				double residual_stress(void) const;

				static StrainMeasure strain_measure(void);
				static StrainMeasure strain_measure(StrainMeasure);

				uint32_t force_set(void) const override;

			protected:
				//analysis
				void check(void) override;
				void setup(void) override;
				void update(void) override;
				void restore(void) override;
				void compute_inertia(analysis::Data&) const;
				void compute_forces(double*, const double*) override;

				//draw
				uint32_t draw_segments(const draw::Data&) const override;
				void draw_frames(const draw::Data&, math::Vec3*, math::Mat3*) const override;

				//data
				double m_sr;
				materials::Point m_point;
				static StrainMeasure m_strain_measure;
			};
		}
	}
}