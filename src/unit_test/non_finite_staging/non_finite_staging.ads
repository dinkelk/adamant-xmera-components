-- Unit test support for parameter rejection tests that stage a non-finite float.
package Non_Finite_Staging is

   -- True when staging rejects a non-finite element of a packed float array. Some
   -- compilers evaluate the validity of such an element on its stored bytes, before
   -- putting them in native order, and accept one. A test asks this before it
   -- stages a non-finite element, since an accepted one cannot be validated.
   function Is_Rejected return Boolean;

end Non_Finite_Staging;
