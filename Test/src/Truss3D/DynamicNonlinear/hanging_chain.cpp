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
#include "FEA/inc/Boundary/Loads/LoadCase.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicNonlinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Chain of uniform bars hanging from one end, with gravity along -3. The small transverse motions of a hanging chain
	have the shapes J0(z * sqrt(s / L)) and the frequencies w = z / 2 * sqrt(g / L), where s is the distance to the free
	end and z is a zero of the Bessel function J0 (Bernoulli). Two first modes in quadrature are combined, so that the
	chain keeps its shape and turns around the vertical: u1 = a * J0 * cos(w * t) and u2 = a * J0 * sin(w * t).
	The nodes are created on the initial shape, so the bars start unstretched, and the small
	static stretch due to the weight is given as initial state, which avoids axial vibrations.
*/

//data
static const double np = 3;
static const uint32_t ne = 50;
static const double L = 1.00e+00;
static const double a = 2.00e-02;
static const double g = 9.81e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;
static const double z = 2.404825557695773;
static const double w = z / 2 * sqrt(g / L);

static double shape(double s)
{
	return a * std::cyl_bessel_j(0, z * sqrt(s / L));
}

void test::truss3D::dynamic_nonlinear::hanging_chain(void)
{
	//data
	fea::Model model;
	const double h = L / ne;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	double x3 = 0;
	model.mesh()->create_node(0, 0, 0);
	for(uint32_t i = 1; i <= ne; i++)
	{
		const double x1 = shape(L - i * h);
		const double dx = shape(L - i * h) - shape(L - i * h + h);
		model.mesh()->create_node(x1, 0, x3 -= sqrt(h * h - dx * dx));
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
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	model.boundary()->create_support(0, dof::Translation_2);
	model.boundary()->create_support(0, dof::Translation_3);
	//initials and loads
	const double m = r * section.area() * h;
	model.boundary()->create_load_case();
	model.boundary()->create_load_combination(0, false, 1);
	for(uint32_t i = 1; i <= ne; i++)
	{
		const double x = i * h;
		model.boundary()->create_initial(i, dof::Translation_2, 0, w * shape(L - x));
		model.boundary()->create_initial(i, dof::Translation_3, -r * g / E * (L * x - x * x / 2), 0);
		model.boundary()->load_case(0)->create_load_node(i, dof::Translation_3, -(i < ne ? m : m / 2) * g);
	}
	//setup
	model.analysis()->solver_dynamic_nonlinear()->enable();
	model.analysis()->solver_dynamic_nonlinear()->silent(true);
	model.analysis()->solver_dynamic_nonlinear()->time_max(np * 2 * M_PI / w);
	model.analysis()->solver_dynamic_nonlinear()->step_max(2000);
	model.analysis()->solver_dynamic_nonlinear()->load_combination(0);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_nonlinear()->watch_dof().dof(dof::Translation_1);
	model.analysis()->solver_dynamic_nonlinear()->convergence().tolerance(1.00e-06);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain");
	model.analysis()->solver_dynamic_nonlinear()->save("Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt", {
		{ne / 2, dof::Translation_1}, {ne / 2, dof::Translation_2}, {ne, dof::Translation_1}, {ne, dof::Translation_2}
	});
	//validator
	for(uint32_t i = 0; i < 4; i++)
	{
		const double b = shape(i < 2 ? L / 2 : 0);
		validator.create_item();
		validator.item(i)->tolerance(5.00e-03);
		validator.item(i)->load_numeric("Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/data.txt", 12, 3 * i);
		validator.item(i)->function([i, b](double t){ return i % 2 == 0 ? b * (cos(w * t) - 1) : b * sin(w * t); });
	}
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 3D/Dynamic Nonlinear/Hanging Chain/plot.gp");
}