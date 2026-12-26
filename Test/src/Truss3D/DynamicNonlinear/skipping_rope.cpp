//std
#include <cmath>

//Test
#include "FEA/Test/inc/Truss3D.hpp"

//Sections
#include "Sections/inc/Circle.hpp"

//Materials
#include "Materials/inc/Mechanic/Uniaxial.hpp"

//Math
#include "Math/inc/Validation/Validator.hpp"

//FEA
#include "FEA/inc/Model.hpp"

#include "FEA/inc/Draw/Engine.hpp"

#include "FEA/inc/Mesh/Mesh.hpp"
#include "FEA/inc/Mesh/Nodes/DOF.hpp"
#include "FEA/inc/Mesh/Elements/Type.hpp"
#include "FEA/inc/Mesh/Elements/Mechanic/Truss3D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Chain of uniform bars with both ends fixed, turning around the line between them without gravity. In the turning
	frame the shape is steady: the axial component h of the tension is constant, and the distance y to the axis follows
	y = a * sn(b * x, k), where a = k * D / ((1 - k^2) * K(k)), b = 2 * K(k) / D and D is the distance between the ends.
	The arc length is s = 2 * E(p, k) / (b * (1 - k^2)) - x, with p = am(b * x, k), and the tension is h * ds/dx, with
	h = r * A * (w * a * (1 - k^2) / (2 * k))^2. The nodes are created on this shape at equal arc lengths, and the
	tension is given to the bars as residual stress. The angular velocity w does not change the shape.
	There are no loads, so a fixed tolerance is used in the convergence.
*/

//data
static const double np = 3;
static const uint32_t ne = 60;
static const double k = 6.00e-01;
static const double D = 1.00e+00;
static const double w = 4.00e+00 * M_PI;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;
static const double c = 1 - k * k;
static const double b = 2 * std::comp_ellint_1(k) / D;
static const double a = k * D / c / std::comp_ellint_1(k);

static double length(double p)
{
	return 2 * std::ellint_2(k, p) / b / c - std::ellint_1(k, p) / b;
}
static double amplitude(double s)
{
	double p1 = 0, p2 = M_PI;
	for(uint32_t i = 0; i < 60; i++)
	{
		const double pm = (p1 + p2) / 2;
		(length(pm) < s ? p1 : p2) = pm;
	}
	return (p1 + p2) / 2;
}
static double stress(double p)
{
	const double h = r * pow(w * a * c / k / 2, 2);
	return h * (2 * (1 - pow(k * sin(p), 2)) / c - 1);
}

void test::truss3D::dynamic_nonlinear::skipping_rope(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	const double ds = length(M_PI) / ne;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		const double p = amplitude(i * ds);
		model.mesh()->create_node(std::ellint_1(k, p) / b, a * sin(p), 0);
		if(i != 0 && i != ne) model.boundary()->create_initial(i, dof::Translation_3, 0, w * a * sin(p));
	}
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss3D, {i, i + 1});
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->material(&material);
		((fea::mesh::elements::Truss3D*) model.mesh()->element(i))->residual_stress(stress(amplitude((i + 0.5) * ds)));
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	for(uint32_t i : {0u, ne})
	{
		model.boundary()->create_support(i, dof::Translation_1);
		model.boundary()->create_support(i, dof::Translation_2);
		model.boundary()->create_support(i, dof::Translation_3);
	}
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * 2 * M_PI / w);
	model.analysis()->solver_dynamic_nonlinear()->step_max(3000);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne / 2);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_2);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	model.analysis()->solver_dynamic_nonlinear()->convergence().type_set(math::solvers::Convergence::Type::Fixed);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope/data.txt", {
		{ne / 4, dof::Translation_2}, {ne / 4, dof::Translation_3}, {ne / 2, dof::Translation_2}, {ne / 2, dof::Translation_3}
	});
	//validator
	for(uint32_t i = 0; i < 4; i++)
	{
		const double y = a * sin(amplitude((i < 2 ? ne / 4 : ne / 2) * ds));
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope/data.txt", 12, 3 * i);
		validator.item(i)->function([i, y](double t){ return i % 2 == 0 ? y * (cos(w * t) - 1) : y * sin(w * t); });
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Skipping Rope/plot.gp");
}