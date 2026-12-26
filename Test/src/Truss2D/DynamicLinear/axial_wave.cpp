//std
#include <cmath>

//Test
#include "FEA/Test/inc/Truss2D.hpp"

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
#include "FEA/inc/Mesh/Elements/Mechanic/Truss2D.hpp"

#include "FEA/inc/Boundary/Boundary.hpp"

#include "FEA/inc/Analysis/Analysis.hpp"
#include "FEA/inc/Analysis/Solvers/DynamicLinear.hpp"

using dof = fea::mesh::nodes::DOF;
using strain = fea::mesh::elements::StrainMeasure;

/*
	Bar fixed at one end with a force applied suddenly to the other one. The force sends a wave of strain P / EA that
	travels with speed c = sqrt(E / r), is reflected at the support with the same sign and at the free end with the
	opposite one. The motion has period 4 * L / c, and a section at distance x from the support moves with the constant
	velocity P * c / EA for t in [(L - x) / c, (L + x) / c], rests, and moves back for t in [(3L - x) / c, (3L + x) / c].
	The displacement of the free end is a triangular wave whose maximum is twice the static value P * L / EA.
*/

//data
static const double np = 2;
static const uint32_t ne = 100;
static const double s = 1.00e-03;
static const double L = 1.00e+00;
static const double d = 1.00e-02;
static const double E = 2.10e+11;
static const double r = 7.85e+03;
static const double c = sqrt(E / r);

static double function(double x, double t)
{
	t = fmod(t, 4 * L / c);
	const double t1 = fmin(fmax(t - (1 * L - x) / c, 0), 2 * x / c);
	const double t2 = fmin(fmax(t - (3 * L - x) / c, 0), 2 * x / c);
	return s * c * (t1 - t2);
}

void test::truss2D::dynamic_linear::axial_wave(void)
{
	//data
	fea::Model model;
	sections::Circle section;
	materials::Uniaxial material;
	math::validation::Validator validator;
	//nodes
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.mesh()->create_node(i * L / ne, 0, 0);
	}
	//section
	section.diameter(d);
	section.compute();
	material.elastic_modulus(E);
	material.specific_mass(r);
	//elements
	for(uint32_t i = 0; i < ne; i++)
	{
		model.mesh()->create_element(fea::mesh::elements::Type::Truss2D, {i, i + 1});
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->section(&section);
		((fea::mesh::elements::Truss2D*) model.mesh()->element(i))->material(&material);
	}
	fea::mesh::elements::Truss::strain_measure(strain::Linear);
	//supports
	model.boundary()->create_support(0, dof::Translation_1);
	for(uint32_t i = 0; i <= ne; i++)
	{
		model.boundary()->create_support(i, dof::Translation_2);
	}
	//loads
	model.boundary()->create_load_combination(0, false, 1);
	model.boundary()->create_load_case(ne, dof::Translation_1, E * section.area() * s);
	//setup
	model.analysis()->solver_dynamic_linear()->enable();
	model.analysis()->solver_dynamic_linear()->silent(true);
	model.analysis()->solver_dynamic_linear()->time_max(np * 4 * L / c);
	model.analysis()->solver_dynamic_linear()->step_max(2000);
	model.analysis()->solver_dynamic_linear()->load_combination(0);
	model.analysis()->solver_dynamic_linear()->watch_dof().node(ne);
	model.analysis()->solver_dynamic_linear()->watch_dof().dof(dof::Translation_1);
	//solve
	model.solve();
	//save
	model.save_results("Test/data/Truss 2D/Dynamic Linear/Axial Wave");
	model.analysis()->solver_dynamic_linear()->save("Test/data/Truss 2D/Dynamic Linear/Axial Wave/data.txt", {
		{ne / 2, dof::Translation_1}, {ne, dof::Translation_1}
	});
	//validator
	validator.create_item();
	validator.create_item();
	validator.item(0)->tolerance(5.00e-03);
	validator.item(1)->tolerance(5.00e-03);
	validator.item(0)->function([](double t){ return function(L / 2, t); });
	validator.item(1)->function([](double t){ return function(L / 1, t); });
	validator.item(0)->load_numeric("Test/data/Truss 2D/Dynamic Linear/Axial Wave/data.txt", 6, 0);
	validator.item(1)->load_numeric("Test/data/Truss 2D/Dynamic Linear/Axial Wave/data.txt", 6, 3);
	//validate
	validator.validate();
	//draw
	fea::draw::Engine(&model).start();
	fea::draw::Engine::plot("Test/data/Truss 2D/Dynamic Linear/Axial Wave/plot.gp");
}