function y = research_record(a,w,g,m,T,check)
% Interval mean powers and end-of-interval thermal states.
j = a.n; b = a.c.boundary_C;
shaft = w(3)*pi/30*g(1); wheel = w(1)*pi/30*w(2);
terminal = shaft+sum(m(1:6));
y = [w(4)*3.6;w(2);w(1);w(1)*a.g.p.ratio(2);w(3);g(1);wheel;shaft; ...
    g(2:5);m(1:6);terminal;g(17);m(7:10); ...
    max(b+a.hot*(T(1:j)-b));T(a.pm);T(a.case);T(j+10);T(j+11); ...
    max(T(j+4:j+9));check;shaft-sum(g(2:5))-g(17)-wheel];
end
